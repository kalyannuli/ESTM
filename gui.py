#!/usr/bin/env python3
"""
gui.py  —  ESTM  Embedded System Test & Monitoring  (PC side)
==============================================================
Run on the Test PC.  Connects to tm_responder running inside
the target process on the Raspberry Pi over WiFi / Ethernet.

Features:
  • Live Monitor  — up to 100+ variables, 1-second auto-refresh
  • Value delta highlighting (yellow flash when value changes)
  • Monitor log  — timestamped CSV file, auto-saved
  • Groups (.grp) — save / load named sets of monitor variables
  • Target panel  — Set, +Delta, −Delta, Toggle, Ramp write modes
  • CREAD live chart per variable
  • Script runner (Python scripts with read/write/log API)
  • Dark "Catppuccin" colour theme

Usage:
    python gui.py
    python gui.py --host 192.168.62.135 --port 5555
    python gui.py --host 192.168.62.135 --symtab symbol_table.csv
"""

import argparse
import csv
import json
import os
import socket
import struct
import threading
import time
import tkinter as tk
from collections import deque
from tkinter import filedialog, messagebox, scrolledtext, ttk
from typing import Optional

# ─── local import (same directory) ────────────────────────────────────
from tm_protocol import (
    HEADER_FMT, HEADER_SIZE, MAGIC,
    CMD_READ, CMD_WRITE, CMD_CREAD, CMD_STOP,
    encode_read, encode_write, encode_cread, encode_stop,
    decode_response, interpret_value, value_to_bytes, numeric_value,
    cmd_name,
)


# ══════════════════════════════════════════════════════════════════════
#  ETHERNET TRANSPORT
# ══════════════════════════════════════════════════════════════════════

class EthernetTransport:
    def __init__(self, host: str, port: int):
        self.host      = host
        self.port      = int(port)
        self._sock: Optional[socket.socket] = None
        self._lock     = threading.Lock()
        self.connected = False

    def connect(self) -> bool:
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(5.0)
            s.connect((self.host, self.port))
            s.settimeout(None)
            self._sock     = s
            self.connected = True
            return True
        except Exception:
            self.connected = False
            return False

    def disconnect(self):
        if self._sock:
            try: self._sock.close()
            except Exception: pass
        self._sock     = None
        self.connected = False

    def send(self, data: bytes) -> bool:
        if not self._sock:
            return False
        try:
            with self._lock:
                self._sock.sendall(data)
            return True
        except Exception:
            self.connected = False
            return False

    def receive(self, n: int, timeout: float = 2.0) -> Optional[bytes]:
        if not self._sock:
            return None
        try:
            self._sock.settimeout(timeout)
            buf = b""
            while len(buf) < n:
                chunk = self._sock.recv(n - len(buf))
                if not chunk:
                    break
                buf += chunk
            self._sock.settimeout(None)
            return buf if len(buf) == n else None
        except Exception:
            return None


# ══════════════════════════════════════════════════════════════════════
#  PROTOCOL ENGINE
# ══════════════════════════════════════════════════════════════════════

class ProtocolEngine:
    def __init__(self):
        self.transport: Optional[EthernetTransport] = None
        self._lock = threading.Lock()

    def connect(self, host: str, port: int) -> bool:
        self.transport = EthernetTransport(host, int(port))
        return self.transport.connect()

    def disconnect(self):
        if self.transport:
            self.transport.disconnect()
        self.transport = None

    @property
    def connected(self) -> bool:
        return self.transport is not None and self.transport.connected

    def read_variable(self, address: int, num_bytes: int) -> Optional[bytes]:
        if not self.connected:
            return None
        with self._lock:
            if not self.transport.send(encode_read(address, num_bytes)):
                return None
            raw = self.transport.receive(HEADER_SIZE + num_bytes)
        resp = decode_response(raw) if raw else None
        return resp.data if resp else None

    def write_variable(self, address: int, data: bytes) -> bool:
        if not self.connected:
            return False
        with self._lock:
            if not self.transport.send(encode_write(address, data)):
                return False
            raw = self.transport.receive(HEADER_SIZE + 1)
        return (raw is not None and
                len(raw) > HEADER_SIZE and
                raw[HEADER_SIZE] == 0x00)

    def start_cread(self, address: int, num_bytes: int, interval_ms: int):
        if self.connected:
            self.transport.send(encode_cread(address, num_bytes, interval_ms))

    def stop_cread(self):
        if self.connected:
            self.transport.send(encode_stop())

    def receive_cread_packet(self, num_bytes: int) -> Optional[bytes]:
        if not self.connected:
            return None
        raw  = self.transport.receive(HEADER_SIZE + num_bytes, timeout=1.0)
        resp = decode_response(raw) if raw else None
        return resp.data if resp else None


# ══════════════════════════════════════════════════════════════════════
#  SYMBOL TABLE
# ══════════════════════════════════════════════════════════════════════

class SymbolTable:
    def __init__(self):
        self.symbols: list = []

    def load(self, path: str):
        self.symbols.clear()
        with open(path, newline="") as f:
            reader = csv.DictReader(f)
            for row in reader:
                addr_str = row.get("Real_Address",
                           row.get("Address", "0x0")).strip()
                try:
                    addr = int(addr_str, 16)
                except ValueError:
                    addr = 0
                self.symbols.append({
                    "name":    row.get("Name",       "").strip(),
                    "address": addr,
                    "type":    row.get("Type",       "int/float").strip(),
                    "size":    int(row.get("Size_bytes", 4)),
                    "section": row.get("Section",    "").strip(),
                })

    def find(self, name: str) -> Optional[dict]:
        for s in self.symbols:
            if s["name"] == name:
                return s
        return None


# ══════════════════════════════════════════════════════════════════════
#  GROUP FILE  (.grp)
#  JSON format:
#  {
#    "group_name": "Motor_Control",
#    "description": "Motor speed and cmd",
#    "variables": ["Mtr_Speed", "Mtr_Cmd", ...]
#  }
# ══════════════════════════════════════════════════════════════════════

def load_group(path: str) -> dict:
    with open(path) as f:
        return json.load(f)


def save_group(path: str, name: str, description: str, variables: list):
    data = {
        "group_name":  name,
        "description": description,
        "variables":   variables,
    }
    with open(path, "w") as f:
        json.dump(data, f, indent=2)


# ══════════════════════════════════════════════════════════════════════
#  COLOUR THEME
# ══════════════════════════════════════════════════════════════════════

class Theme:
    BG      = "#1e1e2e"   # base
    BG2     = "#2a2a3e"   # mantle
    BG3     = "#313145"   # crust
    FG      = "#cdd6f4"   # text
    FG2     = "#a6adc8"   # subtext
    ACC     = "#89b4fa"   # blue
    ACC2    = "#cba6f7"   # mauve
    GREEN   = "#a6e3a1"
    RED     = "#f38ba8"
    ORANGE  = "#fab387"
    YELLOW  = "#f9e2af"
    CYAN    = "#89dceb"
    CHANGED = "#f9e2af"   # yellow flash when value changes


# ══════════════════════════════════════════════════════════════════════
#  MAIN APPLICATION
# ══════════════════════════════════════════════════════════════════════

class ESTMApp:

    MONITOR_MS  = 1000    # 1-second refresh
    CHART_PTS   = 100     # points in live chart
    MAX_MONITOR = 200     # hard upper limit on monitored vars
    LOG_MAX     = 5000    # max log lines kept in memory

    def __init__(self, root: tk.Tk,
                 host: str = "192.168.62.135",
                 port: int = 5555,
                 symtab_path: Optional[str] = None):

        self.root   = root
        self.engine = ProtocolEngine()
        self.symtab = SymbolTable()
        self.host   = host
        self.port   = port
        self.T      = Theme()

        # Monitor state
        self._monitored: dict  = {}        # label → {address,type,size,iid,prev_val}
        self._mon_log_rows: list = []      # for export
        self._mon_log_file: Optional[str] = None
        self._mon_autosave = False

        # Symbol table
        self._all_symbols: list = []

        # CREAD
        self._cread_active = False
        self._cread_var    = ""
        self._chart_data: deque = deque(maxlen=self.CHART_PTS)

        # Target ramp
        self._ramp_running = False

        root.title("ESTM  —  Embedded System Test & Monitoring  v2.0")
        root.geometry("1400x860")
        root.minsize(1100, 700)
        root.configure(bg=self.T.BG)

        self._apply_style()
        self._build_ui()
        self._schedule_monitor()

        if symtab_path:
            self._load_csv(symtab_path)

    # ── ttk Style ─────────────────────────────────────────────────────
    def _apply_style(self):
        T = self.T
        s = ttk.Style()
        s.theme_use("clam")
        s.configure(".",
                    background=T.BG, foreground=T.FG, font=("Consolas", 10))
        s.configure("TFrame",       background=T.BG)
        s.configure("TLabel",       background=T.BG, foreground=T.FG)
        s.configure("TButton",      background=T.BG3, foreground=T.FG,
                    relief="flat", padding=4)
        s.map("TButton",
              background=[("active", T.ACC)], foreground=[("active", T.BG)])
        s.configure("TLabelframe",  background=T.BG, foreground=T.ACC)
        s.configure("TLabelframe.Label",
                    background=T.BG, foreground=T.ACC,
                    font=("Consolas", 10, "bold"))
        s.configure("Treeview",
                    background=T.BG2, foreground=T.FG,
                    fieldbackground=T.BG2, rowheight=22)
        s.configure("Treeview.Heading",
                    background=T.BG3, foreground=T.ACC,
                    font=("Consolas", 10, "bold"))
        s.map("Treeview", background=[("selected", "#45475a")])
        s.configure("TPanedwindow", background=T.BG)
        s.configure("TScrollbar",   background=T.BG3, troughcolor=T.BG2)
        s.configure("TCombobox",    background=T.BG2, foreground=T.FG,
                    fieldbackground=T.BG2, selectbackground=T.BG3)
        s.configure("TNotebook",    background=T.BG, tabmargins=0)
        s.configure("TNotebook.Tab",
                    background=T.BG3, foreground=T.FG2,
                    padding=[10, 4])
        s.map("TNotebook.Tab",
              background=[("selected", T.BG2)],
              foreground=[("selected", T.ACC)])

    # ── Top-level layout ──────────────────────────────────────────────
    def _build_ui(self):
        r = self.root
        r.columnconfigure(0, weight=1)
        r.rowconfigure(1, weight=1)
        self._build_topbar(r)

        paned = ttk.PanedWindow(r, orient="horizontal")
        paned.grid(row=1, column=0, sticky="nsew", padx=6, pady=4)

        self._build_left(paned)
        self._build_center(paned)
        self._build_right(paned)

        self._build_bottom(r)
        self._build_statusbar(r)

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # TOP BAR
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    def _build_topbar(self, root):
        T   = self.T
        bar = tk.Frame(root, bg=T.BG3, pady=7, padx=10)
        bar.grid(row=0, column=0, sticky="ew")

        # Title
        tk.Label(bar, text="ESTM", bg=T.BG3, fg=T.ACC,
                 font=("Consolas", 16, "bold")).pack(side="left", padx=(0,16))

        # Host / Port
        tk.Label(bar, text="Host:", bg=T.BG3, fg=T.FG).pack(side="left")
        self._e_host = tk.Entry(bar, width=18, bg=T.BG2, fg=T.FG,
                                insertbackground=T.FG, relief="flat", bd=4)
        self._e_host.insert(0, self.host)
        self._e_host.pack(side="left", padx=4)

        tk.Label(bar, text="Port:", bg=T.BG3, fg=T.FG).pack(side="left")
        self._e_port = tk.Entry(bar, width=7, bg=T.BG2, fg=T.FG,
                                insertbackground=T.FG, relief="flat", bd=4)
        self._e_port.insert(0, str(self.port))
        self._e_port.pack(side="left", padx=4)

        self._btn_conn = tk.Button(
            bar, text="  Connect  ",
            bg=T.ACC, fg=T.BG, font=("Consolas", 10, "bold"),
            relief="flat", padx=8, command=self._toggle_connect)
        self._btn_conn.pack(side="left", padx=10)

        self._lbl_conn = tk.Label(bar, text="●  Disconnected",
                                   bg=T.BG3, fg=T.RED,
                                   font=("Consolas", 10))
        self._lbl_conn.pack(side="left", padx=4)

        # Right-side buttons
        for txt, cmd in [
            ("Clear log",       self._clear_log),
            ("Run script",      self._run_script_dialog),
            ("Load CSV",        self._load_csv_dialog),
        ]:
            tk.Button(bar, text=txt, bg=T.BG2, fg=T.FG, relief="flat",
                      padx=8, command=cmd).pack(side="right", padx=4)

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # LEFT  —  Symbol table + Group manager
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    def _build_left(self, paned):
        T     = self.T
        outer = ttk.LabelFrame(paned, text=" Symbol Table ", padding=4)
        paned.add(outer, weight=1)
        outer.columnconfigure(0, weight=1)
        outer.rowconfigure(0, weight=1)

        # Treeview
        cols = ("Name", "Addr", "Type", "Size")
        self._sym_tree = ttk.Treeview(outer, columns=cols,
                                       show="headings", height=30)
        cw = {"Name": 130, "Addr": 100, "Type": 95, "Size": 45}
        for c in cols:
            self._sym_tree.heading(
                c, text=c,
                command=lambda col=c: self._sort_symtab(col))
            self._sym_tree.column(c, width=cw[c], anchor="w")

        sb = ttk.Scrollbar(outer, command=self._sym_tree.yview)
        self._sym_tree.configure(yscroll=sb.set)
        self._sym_tree.grid(row=0, column=0, sticky="nsew")
        sb.grid(row=0, column=1, sticky="ns")

        self._sym_tree.bind("<Double-1>", self._on_sym_dbl)
        self._sym_tree.bind("<Return>",   self._on_sym_dbl)
        self._sym_tree.bind("<Button-3>", self._on_sym_rclick)

        # Filter row
        fb = tk.Frame(outer, bg=T.BG)
        fb.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(4, 0))
        tk.Label(fb, text="Filter:", bg=T.BG, fg=T.FG).pack(side="left")
        self._filter_var = tk.StringVar()
        self._filter_var.trace_add("write", self._apply_filter)
        tk.Entry(fb, textvariable=self._filter_var,
                 bg=T.BG2, fg=T.FG,
                 insertbackground=T.FG, relief="flat", bd=4).pack(
            side="left", fill="x", expand=True, padx=4)
        self._sym_count = tk.Label(fb, text="0 syms",
                                    bg=T.BG, fg=T.FG2,
                                    font=("Consolas", 9))
        self._sym_count.pack(side="right")

        # Action buttons
        ab = tk.Frame(outer, bg=T.BG)
        ab.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(4, 0))
        for txt, cmd, bg, fg in [
            ("Add to Monitor", self._sym_add_monitor, T.ACC,  T.BG),
            ("Add All",        self._sym_add_all,     T.BG3,  T.FG),
        ]:
            tk.Button(ab, text=txt, bg=bg, fg=fg, relief="flat",
                      padx=6, command=cmd).pack(side="left", padx=3)

        # ── Group manager ─────────────────────────────────────────────
        grp = ttk.LabelFrame(outer, text=" Groups (.grp) ", padding=4)
        grp.grid(row=3, column=0, columnspan=2, sticky="ew", pady=(8, 0))

        tk.Label(grp, text="Name:", bg=T.BG, fg=T.FG).grid(
            row=0, column=0, sticky="w")
        self._grp_name = tk.Entry(grp, width=16, bg=T.BG2, fg=T.FG,
                                   insertbackground=T.FG, relief="flat", bd=4)
        self._grp_name.grid(row=0, column=1, sticky="ew", padx=4)
        grp.columnconfigure(1, weight=1)

        bf = tk.Frame(grp, bg=T.BG)
        bf.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(4, 0))
        tk.Button(bf, text="Load .grp", bg=T.BG3, fg=T.FG,
                  relief="flat", padx=6,
                  command=self._load_group).pack(side="left", padx=2)
        tk.Button(bf, text="Save .grp", bg=T.BG3, fg=T.FG,
                  relief="flat", padx=6,
                  command=self._save_group).pack(side="left", padx=2)
        tk.Button(bf, text="New .grp from symtab",
                  bg=T.BG3, fg=T.FG, relief="flat", padx=6,
                  command=self._save_group_from_symtab).pack(
                      side="left", padx=2)

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # CENTER  —  Live monitor
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    def _build_center(self, paned):
        T     = self.T
        frame = ttk.LabelFrame(paned, text=" Live Monitor  (1 s refresh) ",
                               padding=4)
        paned.add(frame, weight=3)
        frame.columnconfigure(0, weight=1)
        frame.rowconfigure(0, weight=1)

        # Monitor tree
        cols = ("Variable", "Address", "Type", "Value", "Delta", "Raw", "Status")
        self._mon_tree = ttk.Treeview(frame, columns=cols,
                                       show="headings", height=28)
        cw = {"Variable": 140, "Address": 110, "Type": 100,
              "Value": 110, "Delta": 90, "Raw": 110, "Status": 60}
        for c in cols:
            self._mon_tree.heading(c, text=c)
            self._mon_tree.column(c, width=cw[c], anchor="w")

        sb = ttk.Scrollbar(frame, command=self._mon_tree.yview)
        self._mon_tree.configure(yscroll=sb.set)
        self._mon_tree.grid(row=0, column=0, sticky="nsew")
        sb.grid(row=0, column=1, sticky="ns")

        # Tags
        self._mon_tree.tag_configure("ok",      foreground=T.FG)
        self._mon_tree.tag_configure("changed",  foreground=T.YELLOW)
        self._mon_tree.tag_configure("err",      foreground=T.RED)
        self._mon_tree.tag_configure("altrow",   background="#252538")

        # Right-click on monitor row
        self._mon_tree.bind("<Button-3>", self._on_mon_rclick)
        self._mon_tree.bind("<Double-1>", self._on_mon_dbl)

        # Toolbar
        br = tk.Frame(frame, bg=T.BG)
        br.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(5, 0))

        for txt, cmd, bg, fg in [
            ("Remove",       self._remove_selected,   T.BG3,   T.FG),
            ("Clear all",    self._clear_monitor,     T.BG3,   T.FG),
            ("Read now",     self._read_all_now,      T.ACC,   T.BG),
            ("Export log",   self._export_mon_log,    T.BG3,   T.FG),
        ]:
            tk.Button(br, text=txt, bg=bg, fg=fg, relief="flat",
                      padx=7, command=cmd).pack(side="left", padx=3)

        # Auto-save toggle
        self._autosave_var = tk.BooleanVar(value=False)
        tk.Checkbutton(br, text="Auto-save log",
                       variable=self._autosave_var,
                       bg=T.BG, fg=T.FG, selectcolor=T.BG3,
                       activebackground=T.BG,
                       command=self._toggle_autosave).pack(
            side="left", padx=8)

        # Monitor count
        self._mon_count_lbl = tk.Label(br, text="0 vars",
                                        bg=T.BG, fg=T.FG2,
                                        font=("Consolas", 9))
        self._mon_count_lbl.pack(side="right", padx=6)

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # RIGHT  —  Log + Live chart
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    def _build_right(self, paned):
        T     = self.T
        frame = ttk.LabelFrame(paned, text=" Log ", padding=4)
        paned.add(frame, weight=1)
        frame.columnconfigure(0, weight=1)
        frame.rowconfigure(0, weight=1)

        self._log_box = scrolledtext.ScrolledText(
            frame, height=24, state="disabled",
            bg=T.BG2, fg=T.FG, font=("Consolas", 9),
            insertbackground=T.FG, relief="flat")
        self._log_box.grid(row=0, column=0, sticky="nsew")
        for tag, fg in [
            ("read",  T.CYAN),    ("write", T.ORANGE),
            ("info",  T.ACC2),    ("err",   T.RED),
            ("ok",    T.GREEN),   ("warn",  T.YELLOW),
        ]:
            self._log_box.tag_config(tag, foreground=fg)

        # Save log button
        tk.Button(frame, text="Save log", bg=T.BG3, fg=T.FG,
                  relief="flat", padx=8,
                  command=self._save_log).grid(
            row=1, column=0, sticky="w", pady=(4, 0))

        # Live chart
        cf = ttk.LabelFrame(frame, text=" Live chart  (CREAD) ", padding=4)
        cf.grid(row=2, column=0, sticky="ew", pady=(8, 0))
        self._chart = tk.Canvas(cf, height=130,
                                 bg="#11111b", highlightthickness=0)
        self._chart.pack(fill="x", expand=True)

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # BOTTOM  —  Tabbed: Read/Write/CREAD | Target write logic
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    def _build_bottom(self, root):
        T   = self.T
        nb  = ttk.Notebook(root)
        nb.grid(row=2, column=0, sticky="ew", padx=6, pady=(0, 2))

        self._build_cmd_tab(nb, T)
        self._build_target_tab(nb, T)

    def _build_cmd_tab(self, nb, T):
        """READ / WRITE / CREAD commands tab."""
        tab = tk.Frame(nb, bg=T.BG3)
        nb.add(tab, text="  Commands  ")

        # Row 1 — field inputs
        r1 = tk.Frame(tab, bg=T.BG3)
        r1.pack(fill="x", pady=(6, 2), padx=8)

        tk.Label(r1, text="Variable:", bg=T.BG3, fg=T.FG).pack(side="left")
        self._e_varname = tk.Entry(r1, width=18, bg=T.BG2, fg=T.FG,
                                    insertbackground=T.FG, relief="flat", bd=4)
        self._e_varname.pack(side="left", padx=4)

        tk.Label(r1, text="Address:", bg=T.BG3, fg=T.FG).pack(side="left")
        self._e_addr = tk.Entry(r1, width=13, bg=T.BG2, fg=T.FG,
                                 insertbackground=T.FG, relief="flat", bd=4)
        self._e_addr.pack(side="left", padx=4)

        tk.Label(r1, text="Size:", bg=T.BG3, fg=T.FG).pack(side="left")
        self._e_size = tk.Entry(r1, width=5, bg=T.BG2, fg=T.FG,
                                 insertbackground=T.FG, relief="flat", bd=4)
        self._e_size.insert(0, "4")
        self._e_size.pack(side="left", padx=4)

        tk.Label(r1, text="Type:", bg=T.BG3, fg=T.FG).pack(side="left")
        self._e_type = ttk.Combobox(r1, width=12,
            values=["int/float", "bool/char", "short", "double", "int"])
        self._e_type.set("int/float")
        self._e_type.pack(side="left", padx=4)

        # Row 2 — action buttons
        r2 = tk.Frame(tab, bg=T.BG3)
        r2.pack(fill="x", pady=(2, 6), padx=8)

        for txt, cmd, bg, fg in [
            ("  READ  ",   self._do_read,   T.ACC,    T.BG),
            ("  WRITE  ",  self._do_write,  T.ORANGE, T.BG),
            ("  CREAD  ",  self._do_cread,  T.GREEN,  T.BG),
            ("  STOP  ",   self._do_stop,   T.RED,    T.BG),
        ]:
            tk.Button(r2, text=txt, bg=bg, fg=fg,
                      font=("Consolas", 10, "bold"),
                      relief="flat", padx=6, command=cmd).pack(
                side="left", padx=3)

        tk.Label(r2, text="   Write value:", bg=T.BG3, fg=T.FG).pack(side="left")
        self._e_wval = tk.Entry(r2, width=14, bg=T.BG2, fg=T.FG,
                                 insertbackground=T.FG, relief="flat", bd=4)
        self._e_wval.pack(side="left", padx=4)

        tk.Label(r2, text="Interval(ms):", bg=T.BG3, fg=T.FG).pack(side="left")
        self._e_interval = tk.Entry(r2, width=7, bg=T.BG2, fg=T.FG,
                                     insertbackground=T.FG, relief="flat", bd=4)
        self._e_interval.insert(0, "500")
        self._e_interval.pack(side="left", padx=4)

        tk.Button(r2, text="Add to Monitor",
                  bg=T.BG2, fg=T.FG, relief="flat", padx=8,
                  command=self._add_to_monitor).pack(side="left", padx=12)

    def _build_target_tab(self, nb, T):
        """Target write logic tab — change variable values interactively."""
        tab = tk.Frame(nb, bg=T.BG3)
        nb.add(tab, text="  Target  ")

        # ── Variable selection row ────────────────────────────────────
        r1 = tk.Frame(tab, bg=T.BG3)
        r1.pack(fill="x", pady=(6, 2), padx=8)

        tk.Label(r1, text="Variable:", bg=T.BG3, fg=T.FG).pack(side="left")
        self._tgt_var = tk.Entry(r1, width=20, bg=T.BG2, fg=T.FG,
                                  insertbackground=T.FG, relief="flat", bd=4)
        self._tgt_var.pack(side="left", padx=4)

        tk.Button(r1, text="Resolve", bg=T.BG2, fg=T.FG, relief="flat",
                  padx=6, command=self._tgt_resolve).pack(side="left")

        tk.Label(r1, text="   Addr:", bg=T.BG3, fg=T.FG).pack(side="left")
        self._tgt_addr_lbl = tk.Label(r1, text="—", width=12,
                                       bg=T.BG2, fg=T.CYAN,
                                       font=("Consolas", 10))
        self._tgt_addr_lbl.pack(side="left", padx=4)

        tk.Label(r1, text="Type:", bg=T.BG3, fg=T.FG).pack(side="left")
        self._tgt_type_lbl = tk.Label(r1, text="—", width=12,
                                       bg=T.BG2, fg=T.FG2,
                                       font=("Consolas", 10))
        self._tgt_type_lbl.pack(side="left", padx=4)

        tk.Label(r1, text="Current:", bg=T.BG3, fg=T.FG).pack(side="left")
        self._tgt_cur_lbl = tk.Label(r1, text="—", width=14,
                                      bg=T.BG2, fg=T.GREEN,
                                      font=("Consolas", 11, "bold"))
        self._tgt_cur_lbl.pack(side="left", padx=4)

        tk.Button(r1, text="↻ Refresh", bg=T.BG2, fg=T.FG, relief="flat",
                  padx=6, command=self._tgt_refresh).pack(side="left", padx=4)

        # ── Write controls row ────────────────────────────────────────
        r2 = tk.Frame(tab, bg=T.BG3)
        r2.pack(fill="x", pady=(2, 6), padx=8)

        # SET
        tk.Label(r2, text="Set value:", bg=T.BG3, fg=T.FG).pack(side="left")
        self._tgt_val = tk.Entry(r2, width=14, bg=T.BG2, fg=T.FG,
                                  insertbackground=T.FG, relief="flat", bd=4)
        self._tgt_val.pack(side="left", padx=4)
        tk.Button(r2, text="SET", bg=T.ORANGE, fg=T.BG,
                  font=("Consolas", 10, "bold"),
                  relief="flat", padx=8,
                  command=self._tgt_set).pack(side="left", padx=4)

        # DELTA
        tk.Label(r2, text="   Delta:", bg=T.BG3, fg=T.FG).pack(side="left")
        self._tgt_delta = tk.Entry(r2, width=10, bg=T.BG2, fg=T.FG,
                                    insertbackground=T.FG, relief="flat", bd=4)
        self._tgt_delta.insert(0, "1")
        self._tgt_delta.pack(side="left", padx=4)
        tk.Button(r2, text="  +Δ  ", bg=T.GREEN, fg=T.BG,
                  font=("Consolas", 10, "bold"),
                  relief="flat", padx=6,
                  command=lambda: self._tgt_delta_apply(+1)).pack(
            side="left", padx=2)
        tk.Button(r2, text="  −Δ  ", bg=T.RED, fg=T.BG,
                  font=("Consolas", 10, "bold"),
                  relief="flat", padx=6,
                  command=lambda: self._tgt_delta_apply(-1)).pack(
            side="left", padx=2)

        # TOGGLE
        tk.Button(r2, text=" TOGGLE ", bg=T.ACC2, fg=T.BG,
                  font=("Consolas", 10, "bold"),
                  relief="flat", padx=6,
                  command=self._tgt_toggle).pack(side="left", padx=8)

        # RAMP
        tk.Label(r2, text="Ramp→", bg=T.BG3, fg=T.FG).pack(side="left")
        self._tgt_ramp_end = tk.Entry(r2, width=10, bg=T.BG2, fg=T.FG,
                                       insertbackground=T.FG, relief="flat", bd=4)
        self._tgt_ramp_end.pack(side="left", padx=4)
        tk.Label(r2, text="steps:", bg=T.BG3, fg=T.FG).pack(side="left")
        self._tgt_ramp_steps = tk.Entry(r2, width=6, bg=T.BG2, fg=T.FG,
                                         insertbackground=T.FG, relief="flat", bd=4)
        self._tgt_ramp_steps.insert(0, "10")
        self._tgt_ramp_steps.pack(side="left", padx=4)
        tk.Label(r2, text="ms:", bg=T.BG3, fg=T.FG).pack(side="left")
        self._tgt_ramp_ms = tk.Entry(r2, width=6, bg=T.BG2, fg=T.FG,
                                      insertbackground=T.FG, relief="flat", bd=4)
        self._tgt_ramp_ms.insert(0, "100")
        self._tgt_ramp_ms.pack(side="left", padx=4)
        self._btn_ramp = tk.Button(r2, text="START RAMP",
                                    bg=T.ACC, fg=T.BG,
                                    font=("Consolas", 10, "bold"),
                                    relief="flat", padx=6,
                                    command=self._tgt_ramp_toggle)
        self._btn_ramp.pack(side="left", padx=4)

        # Internal target state
        self._tgt_sym: Optional[dict] = None

    # ── Status bar ────────────────────────────────────────────────────
    def _build_statusbar(self, root):
        T   = self.T
        bar = tk.Frame(root, bg="#11111b", pady=2, padx=10)
        bar.grid(row=3, column=0, sticky="ew")
        self._status_var = tk.StringVar(value="Ready")
        tk.Label(bar, textvariable=self._status_var,
                 bg="#11111b", fg=T.FG2,
                 font=("Consolas", 9)).pack(side="left")

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # CONNECT
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    def _toggle_connect(self):
        T = self.T
        if self.engine.connected:
            self._do_stop()
            self.engine.disconnect()
            self._lbl_conn.config(text="●  Disconnected", fg=T.RED)
            self._btn_conn.config(text="  Connect  ",    bg=T.ACC)
            self._log("Disconnected", "info")
            self._status("Disconnected")
        else:
            host = self._e_host.get().strip()
            port = self._e_port.get().strip()
            self._log(f"Connecting to {host}:{port} …", "info")
            self._status("Connecting…")
            ok = self.engine.connect(host, int(port))
            if ok:
                self._lbl_conn.config(text="●  Connected", fg=T.GREEN)
                self._btn_conn.config(text=" Disconnect ", bg=T.RED)
                self._log(f"Connected → {host}:{port}", "ok")
                self._status(f"Connected  {host}:{port}")
            else:
                self._lbl_conn.config(text="●  Failed", fg=T.RED)
                self._log("Connection FAILED — is tm_responder running on RPi?",
                           "err")
                self._status("Connection failed")

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # SYMBOL TABLE — load, populate, filter, sort
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    def _load_csv_dialog(self):
        path = filedialog.askopenfilename(
            title="Load symbol table CSV",
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")])
        if path:
            self._load_csv(path)

    def _load_csv(self, path: str):
        try:
            self.symtab.load(path)
            self._all_symbols = list(self.symtab.symbols)
            self._populate_symtab(self.symtab.symbols)
            self._log(f"Symbol table: {len(self.symtab.symbols)} symbols  ← {path}",
                      "info")
            self._status(f"{len(self.symtab.symbols)} symbols loaded")
        except Exception as e:
            messagebox.showerror("Load error", str(e))
            self._log(f"Load error: {e}", "err")

    def _populate_symtab(self, symbols):
        self._sym_tree.delete(*self._sym_tree.get_children())
        for s in symbols:
            self._sym_tree.insert("", "end", values=(
                s["name"], f"0x{s['address']:08X}",
                s["type"], s["size"]))
        self._sym_count.config(text=f"{len(symbols)} syms")

    def _apply_filter(self, *_):
        q = self._filter_var.get().lower()
        filtered = [s for s in self._all_symbols
                    if q in s["name"].lower()]
        self._populate_symtab(filtered)

    def _sort_symtab(self, col):
        km = {"Name": "name", "Addr": "address", "Type": "type", "Size": "size"}
        self._all_symbols.sort(key=lambda s: s[km.get(col, "name")])
        self._apply_filter()

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # SYMBOL TABLE events
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    def _on_sym_dbl(self, _=None):
        sel = self._sym_tree.selection()
        if not sel:
            return
        v = self._sym_tree.item(sel[0])["values"]
        # Populate command bar
        self._e_varname.delete(0, "end"); self._e_varname.insert(0, str(v[0]))
        self._e_addr.delete(0, "end");    self._e_addr.insert(0, str(v[1]))
        self._e_size.delete(0, "end");    self._e_size.insert(0, str(v[3]))
        self._e_type.set(str(v[2]))
        # Also pre-fill target
        self._tgt_var.delete(0, "end"); self._tgt_var.insert(0, str(v[0]))

    def _on_sym_rclick(self, event):
        item = self._sym_tree.identify_row(event.y)
        if not item:
            return
        self._sym_tree.selection_set(item)
        v    = self._sym_tree.item(item)["values"]
        T    = self.T
        menu = tk.Menu(self.root, tearoff=0,
                       bg=T.BG3, fg=T.FG,
                       activebackground=T.ACC, activeforeground=T.BG)
        menu.add_command(label=f"READ  {v[0]}",
                         command=lambda: self._quick_read(str(v[0])))
        menu.add_command(label="Add to Monitor",
                         command=lambda: self._add_sym_to_monitor(str(v[0])))
        menu.add_command(label="Open in Target",
                         command=lambda: self._open_in_target(str(v[0])))
        menu.post(event.x_root, event.y_root)

    def _sym_add_monitor(self):
        sel = self._sym_tree.selection()
        for item in sel:
            v = self._sym_tree.item(item)["values"]
            self._add_sym_to_monitor(str(v[0]))

    def _sym_add_all(self):
        for s in self._all_symbols:
            self._add_sym_to_monitor(s["name"])

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # MONITOR — add / remove / update / schedule
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    def _add_sym_to_monitor(self, name: str):
        sym = self.symtab.find(name)
        if sym is None:
            messagebox.showwarning("Not found",
                                   f"'{name}' not in symbol table.\n"
                                   "Load symbol_table.csv first.")
            return
        self._add_raw_to_monitor(name, sym["address"], sym["type"], sym["size"])

    def _add_raw_to_monitor(self, label: str, addr: int,
                             dtype: str, size: int):
        if label in self._monitored:
            return
        if len(self._monitored) >= self.MAX_MONITOR:
            messagebox.showwarning("Limit", f"Max {self.MAX_MONITOR} vars in monitor")
            return
        iid = self._mon_tree.insert("", "end", values=(
            label, f"0x{addr:08X}", dtype, "—", "—", "—", "—"))
        self._monitored[label] = {
            "address":  addr,
            "type":     dtype,
            "size":     size,
            "iid":      iid,
            "prev_val": None,
        }
        self._log(f"Monitor ← {label}  (0x{addr:08X}  {size}B  {dtype})", "info")
        self._mon_count_lbl.config(text=f"{len(self._monitored)} vars")

    def _add_to_monitor(self):
        name = self._e_varname.get().strip()
        if name:
            self._add_sym_to_monitor(name)
        else:
            addr_s = self._e_addr.get().strip()
            try:
                addr  = int(addr_s, 16)
                size  = int(self._e_size.get().strip())
                dtype = self._e_type.get()
                self._add_raw_to_monitor(addr_s, addr, dtype, size)
            except ValueError:
                messagebox.showwarning("Error", "Enter a variable name or hex address")

    def _remove_selected(self):
        for iid in self._mon_tree.selection():
            v     = self._mon_tree.item(iid)["values"]
            label = str(v[0])
            self._mon_tree.delete(iid)
            self._monitored.pop(label, None)
        self._mon_count_lbl.config(text=f"{len(self._monitored)} vars")

    def _clear_monitor(self):
        self._mon_tree.delete(*self._mon_tree.get_children())
        self._monitored.clear()
        self._mon_count_lbl.config(text="0 vars")

    def _read_all_now(self):
        if not self._need_conn():
            return
        for label, info in list(self._monitored.items()):
            data = self.engine.read_variable(info["address"], info["size"])
            if data:
                self._update_row(label, data, info["type"], info)
            else:
                self._mon_tree.item(info["iid"], values=(
                    label, f"0x{info['address']:08X}",
                    info["type"], "?", "?", "?", "ERR"),
                    tags=("err",))

    def _update_row(self, label: str, data: bytes,
                    dtype: str, info: dict):
        val      = interpret_value(data, dtype)
        raw_hex  = data.hex().upper()
        num      = numeric_value(data, dtype)
        prev     = info.get("prev_val")

        # Delta
        if prev is not None and num is not None:
            try:
                delta = f"{num - prev:+.4g}"
            except Exception:
                delta = "—"
        else:
            delta = "—"

        # Tag: changed (yellow) vs ok
        changed = (prev is not None and num is not None and num != prev)
        tag     = "changed" if changed else "ok"

        info["prev_val"] = num

        # Alternate row colour
        all_iids = self._mon_tree.get_children()
        idx      = list(all_iids).index(info["iid"]) if info["iid"] in all_iids else 0
        if tag == "ok" and idx % 2 == 1:
            tag = "altrow"

        self._mon_tree.item(info["iid"], values=(
            label, f"0x{info['address']:08X}",
            dtype, val, delta, raw_hex, "OK"),
            tags=(tag,))

        # Append to monitor log
        ts = time.strftime("%H:%M:%S")
        row = [ts, label, f"0x{info['address']:08X}", dtype, val, raw_hex]
        self._mon_log_rows.append(row)
        if len(self._mon_log_rows) > 50000:
            self._mon_log_rows = self._mon_log_rows[-50000:]

        # Auto-save
        if self._mon_autosave and self._mon_log_file:
            try:
                with open(self._mon_log_file, "a", newline="") as f:
                    csv.writer(f).writerow(row)
            except Exception:
                pass

    def _schedule_monitor(self):
        """Called every MONITOR_MS = 1000 ms."""
        if self.engine.connected and self._monitored:
            for label, info in list(self._monitored.items()):
                data = self.engine.read_variable(info["address"], info["size"])
                if data:
                    self._update_row(label, data, info["type"], info)
                else:
                    self._mon_tree.item(info["iid"], values=(
                        label, f"0x{info['address']:08X}",
                        info["type"], "?", "?", "?", "ERR"),
                        tags=("err",))
        self.root.after(self.MONITOR_MS, self._schedule_monitor)

    # ── Monitor right-click / double-click ────────────────────────────
    def _on_mon_rclick(self, event):
        item = self._mon_tree.identify_row(event.y)
        if not item:
            return
        self._mon_tree.selection_set(item)
        v    = self._mon_tree.item(item)["values"]
        T    = self.T
        menu = tk.Menu(self.root, tearoff=0,
                       bg=T.BG3, fg=T.FG,
                       activebackground=T.ACC, activeforeground=T.BG)
        menu.add_command(label=f"Remove  {v[0]}",
                         command=self._remove_selected)
        menu.add_command(label=f"Open in Target  {v[0]}",
                         command=lambda: self._open_in_target(str(v[0])))
        menu.add_command(label="CREAD this var",
                         command=lambda: self._cread_mon_var(str(v[0])))
        menu.post(event.x_root, event.y_root)

    def _on_mon_dbl(self, _=None):
        sel = self._mon_tree.selection()
        if not sel:
            return
        v = self._mon_tree.item(sel[0])["values"]
        self._open_in_target(str(v[0]))

    def _cread_mon_var(self, name: str):
        """Start CREAD for a variable shown in monitor."""
        self._e_varname.delete(0, "end"); self._e_varname.insert(0, name)
        self._do_cread()

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # GROUPS
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    def _load_group(self):
        path = filedialog.askopenfilename(
            title="Load group file",
            filetypes=[("Group files", "*.grp"),
                       ("JSON files", "*.json"),
                       ("All files", "*.*")])
        if not path:
            return
        try:
            grp  = load_group(path)
            name = grp.get("group_name", os.path.basename(path))
            vars_ = grp.get("variables", [])
            self._grp_name.delete(0, "end"); self._grp_name.insert(0, name)
            added = 0
            for v in vars_:
                sym = self.symtab.find(v)
                if sym:
                    self._add_raw_to_monitor(
                        v, sym["address"], sym["type"], sym["size"])
                    added += 1
                else:
                    self._log(f"Group: '{v}' not in symbol table", "warn")
            self._log(f"Group '{name}' loaded — {added}/{len(vars_)} vars added",
                      "ok")
        except Exception as e:
            messagebox.showerror("Group load error", str(e))
            self._log(f"Group load error: {e}", "err")

    def _save_group(self):
        """Save current monitor variables as a .grp file."""
        name = self._grp_name.get().strip() or "MyGroup"
        path = filedialog.asksaveasfilename(
            title="Save group file",
            initialfile=f"{name}.grp",
            defaultextension=".grp",
            filetypes=[("Group files", "*.grp"),
                       ("JSON files", "*.json"),
                       ("All files", "*.*")])
        if not path:
            return
        vars_ = list(self._monitored.keys())
        try:
            save_group(path, name, "", vars_)
            self._log(f"Group '{name}' saved → {path}  ({len(vars_)} vars)", "ok")
        except Exception as e:
            messagebox.showerror("Group save error", str(e))

    def _save_group_from_symtab(self):
        """Save ALL symbols currently visible in the symtab as a group."""
        name = self._grp_name.get().strip() or "AllSymbols"
        path = filedialog.asksaveasfilename(
            title="Save group from symbol table",
            initialfile=f"{name}.grp",
            defaultextension=".grp",
            filetypes=[("Group files", "*.grp"), ("All files", "*.*")])
        if not path:
            return
        vars_ = [s["name"] for s in self._all_symbols]
        try:
            save_group(path, name, "Auto-generated from symbol table", vars_)
            self._log(f"Group '{name}' saved ({len(vars_)} vars) → {path}", "ok")
        except Exception as e:
            messagebox.showerror("Save error", str(e))

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # MONITOR LOG — export / auto-save
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    def _export_mon_log(self):
        if not self._mon_log_rows:
            messagebox.showinfo("Export", "No monitor log data yet.")
            return
        path = filedialog.asksaveasfilename(
            title="Export monitor log",
            initialfile=f"monitor_log_{time.strftime('%Y%m%d_%H%M%S')}.csv",
            defaultextension=".csv",
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")])
        if not path:
            return
        try:
            with open(path, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["Time", "Variable", "Address",
                             "Type", "Value", "Raw_Hex"])
                w.writerows(self._mon_log_rows)
            self._log(f"Monitor log exported → {path}  "
                      f"({len(self._mon_log_rows)} rows)", "ok")
        except Exception as e:
            messagebox.showerror("Export error", str(e))

    def _toggle_autosave(self):
        if self._autosave_var.get():
            path = filedialog.asksaveasfilename(
                title="Auto-save monitor log to …",
                initialfile=f"mon_autosave_{time.strftime('%Y%m%d_%H%M%S')}.csv",
                defaultextension=".csv",
                filetypes=[("CSV files", "*.csv")])
            if not path:
                self._autosave_var.set(False)
                return
            self._mon_log_file = path
            self._mon_autosave = True
            # Write header
            try:
                with open(path, "w", newline="") as f:
                    csv.writer(f).writerow(
                        ["Time", "Variable", "Address",
                         "Type", "Value", "Raw_Hex"])
            except Exception as e:
                messagebox.showerror("Auto-save error", str(e))
                self._mon_autosave = False
                self._autosave_var.set(False)
                return
            self._log(f"Auto-save ON → {path}", "ok")
        else:
            self._mon_autosave = False
            self._mon_log_file = None
            self._log("Auto-save OFF", "info")

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # COMMANDS — READ / WRITE / CREAD / STOP
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    def _resolve(self):
        name = self._e_varname.get().strip()
        sym  = self.symtab.find(name) if name else None
        if sym:
            return sym["address"], sym["size"], sym["type"], name
        addr_s = self._e_addr.get().strip()
        if not addr_s:
            messagebox.showwarning("Input required",
                                   "Enter a variable name OR a hex address")
            return None, None, None, None
        try:
            addr  = int(addr_s, 16)
            size  = int(self._e_size.get().strip())
            dtype = self._e_type.get()
            return addr, size, dtype, addr_s
        except ValueError:
            messagebox.showerror("Error", "Invalid address or size")
            return None, None, None, None

    def _need_conn(self) -> bool:
        if not self.engine.connected:
            messagebox.showwarning("Not connected",
                                   "Click Connect first.\n"
                                   "Make sure tm_responder is running on the RPi.")
            return False
        return True

    def _quick_read(self, name: str):
        sym = self.symtab.find(name)
        if not sym or not self.engine.connected:
            return
        data = self.engine.read_variable(sym["address"], sym["size"])
        if data:
            val = interpret_value(data, sym["type"])
            self._log(f"READ   {name} = {val}", "read")

    def _do_read(self):
        addr, size, dtype, label = self._resolve()
        if addr is None or not self._need_conn():
            return
        data = self.engine.read_variable(addr, size)
        if data:
            val = interpret_value(data, dtype)
            self._log(f"READ   {label:<24} addr=0x{addr:08X}  "
                      f"value={val}  raw={data.hex().upper()}", "read")
            self._status(f"READ  {label} = {val}")
            if label in self._monitored:
                self._update_row(label, data, dtype, self._monitored[label])
        else:
            self._log(f"READ   {label} → no response", "err")

    def _do_write(self):
        addr, size, dtype, label = self._resolve()
        if addr is None or not self._need_conn():
            return
        val_str = self._e_wval.get().strip()
        if not val_str:
            messagebox.showwarning("Input required", "Enter a value to write")
            return
        try:
            data = value_to_bytes(val_str, dtype, size)
        except Exception as e:
            messagebox.showerror("Value error", str(e))
            return
        ok  = self.engine.write_variable(addr, data)
        tag = "write" if ok else "err"
        self._log(f"WRITE  {label:<24} addr=0x{addr:08X}  "
                  f"value={val_str}  → {'OK' if ok else 'FAIL'}", tag)
        self._status(f"WRITE  {label} = {val_str}  {'OK' if ok else 'FAIL'}")

    def _do_cread(self):
        addr, size, dtype, label = self._resolve()
        if addr is None or not self._need_conn():
            return
        try:
            interval = int(self._e_interval.get().strip())
        except ValueError:
            interval = 500
        self._cread_active = True
        self._cread_var    = label
        self._chart_data.clear()
        self.engine.start_cread(addr, size, interval)
        self._log(f"CREAD  {label:<24} addr=0x{addr:08X}  "
                  f"every {interval}ms …", "info")
        self._status(f"CREAD  {label}  every {interval}ms")

        def _recv():
            while self._cread_active and self.engine.connected:
                data = self.engine.receive_cread_packet(size)
                if data:
                    fval = numeric_value(data, dtype) or 0.0
                    self.root.after(0, self._on_cread_tick,
                                    label, data, dtype, fval)

        threading.Thread(target=_recv, daemon=True).start()

    def _on_cread_tick(self, label, data, dtype, fval):
        val = interpret_value(data, dtype)
        self._log(f"CREAD  {label:<24} = {val}", "read")
        self._chart_data.append(fval)
        self._draw_chart(label, fval)
        if label in self._monitored:
            self._update_row(label, data, dtype, self._monitored[label])

    def _do_stop(self):
        self._cread_active = False
        self._cread_var    = ""
        if self.engine.connected:
            self.engine.stop_cread()
        self._log("CREAD stopped", "info")
        self._status("CREAD stopped")

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # TARGET — value change logic
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    def _open_in_target(self, name: str):
        self._tgt_var.delete(0, "end"); self._tgt_var.insert(0, name)
        self._tgt_resolve()

    def _tgt_resolve(self):
        name = self._tgt_var.get().strip()
        sym  = self.symtab.find(name)
        if not sym:
            messagebox.showwarning("Not found",
                                   f"'{name}' not in symbol table.")
            return
        self._tgt_sym = sym
        self._tgt_addr_lbl.config(text=f"0x{sym['address']:08X}")
        self._tgt_type_lbl.config(text=sym["type"])
        self._tgt_refresh()

    def _tgt_refresh(self):
        if not self._tgt_sym:
            return
        if not self.engine.connected:
            self._tgt_cur_lbl.config(text="(offline)")
            return
        data = self.engine.read_variable(
            self._tgt_sym["address"], self._tgt_sym["size"])
        if data:
            val = interpret_value(data, self._tgt_sym["type"])
            self._tgt_cur_lbl.config(text=val)
        else:
            self._tgt_cur_lbl.config(text="ERR")

    def _tgt_write(self, val_str: str) -> bool:
        sym = self._tgt_sym
        if not sym:
            messagebox.showwarning("Target", "Resolve a variable first")
            return False
        if not self._need_conn():
            return False
        try:
            data = value_to_bytes(val_str, sym["type"], sym["size"])
        except Exception as e:
            messagebox.showerror("Value error", str(e))
            return False
        ok = self.engine.write_variable(sym["address"], data)
        tag = "write" if ok else "err"
        self._log(f"TARGET {sym['name']:<22} = {val_str}  → {'OK' if ok else 'FAIL'}",
                  tag)
        self._status(f"TARGET {sym['name']} = {val_str}  {'OK' if ok else 'FAIL'}")
        if ok:
            self._tgt_cur_lbl.config(text=val_str)
            # Refresh monitor if this var is being monitored
            if sym["name"] in self._monitored:
                info = self._monitored[sym["name"]]
                rd   = self.engine.read_variable(sym["address"], sym["size"])
                if rd:
                    self._update_row(sym["name"], rd, sym["type"], info)
        return ok

    def _tgt_set(self):
        self._tgt_write(self._tgt_val.get().strip())

    def _tgt_delta_apply(self, sign: int):
        """Read current value, apply ±delta, write back."""
        sym = self._tgt_sym
        if not sym or not self._need_conn():
            return
        try:
            delta = float(self._tgt_delta.get().strip()) * sign
        except ValueError:
            messagebox.showerror("Delta error", "Enter a numeric delta")
            return
        data = self.engine.read_variable(sym["address"], sym["size"])
        if not data:
            self._log("TARGET: cannot read current value", "err")
            return
        try:
            cur = numeric_value(data, sym["type"]) or 0.0
            new_val = cur + delta
            self._tgt_write(str(int(new_val)) if "int" in sym["type"].lower()
                            or "char" in sym["type"].lower()
                            else f"{new_val:.6g}")
        except Exception as e:
            messagebox.showerror("Delta error", str(e))

    def _tgt_toggle(self):
        """Toggle boolean/char between 0 and 1."""
        sym = self._tgt_sym
        if not sym or not self._need_conn():
            return
        data = self.engine.read_variable(sym["address"], sym["size"])
        if not data:
            self._log("TARGET: cannot read for toggle", "err")
            return
        cur = numeric_value(data, sym["type"]) or 0.0
        self._tgt_write("0" if cur else "1")

    def _tgt_ramp_toggle(self):
        if self._ramp_running:
            self._ramp_running = False
            self._btn_ramp.config(text="START RAMP", bg=self.T.ACC)
        else:
            self._tgt_ramp_start()

    def _tgt_ramp_start(self):
        sym = self._tgt_sym
        if not sym or not self._need_conn():
            return
        try:
            end_val = float(self._tgt_ramp_end.get().strip())
            steps   = int(self._tgt_ramp_steps.get().strip())
            ms      = int(self._tgt_ramp_ms.get().strip())
        except ValueError:
            messagebox.showerror("Ramp", "Enter numeric end/steps/ms values")
            return
        if steps <= 0:
            return

        data = self.engine.read_variable(sym["address"], sym["size"])
        start_val = numeric_value(data, sym["type"]) or 0.0 if data else 0.0

        self._ramp_running = True
        self._btn_ramp.config(text="STOP RAMP", bg=self.T.RED)
        self._log(f"RAMP   {sym['name']}  {start_val:.4g} → {end_val:.4g}"
                  f"  {steps} steps × {ms}ms", "info")

        def _ramp_thread():
            for i in range(steps + 1):
                if not self._ramp_running:
                    break
                t   = i / steps
                val = start_val + (end_val - start_val) * t
                s   = (str(int(round(val)))
                       if "int" in sym["type"].lower()
                       or "char" in sym["type"].lower()
                       else f"{val:.6g}")
                self.root.after(0, self._tgt_write, s)
                time.sleep(ms / 1000.0)
            self._ramp_running = False
            self.root.after(0, self._btn_ramp.config,
                            {"text": "START RAMP", "bg": self.T.ACC})
            self.root.after(0, self._log, "RAMP finished", "ok")

        threading.Thread(target=_ramp_thread, daemon=True).start()

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # CHART
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    def _draw_chart(self, label: str, latest: float):
        c   = self._chart
        c.delete("all")
        w   = c.winfo_width()
        h   = c.winfo_height()
        if w < 20 or not self._chart_data:
            return
        pts = list(self._chart_data)
        mn  = min(pts)
        mx  = max(pts)
        rng = mx - mn if mx != mn else 1.0
        pad = 26

        def sx(i):
            return pad + (i / max(len(pts) - 1, 1)) * (w - 2 * pad)

        def sy(v):
            return h - pad - ((v - mn) / rng) * (h - 2 * pad)

        for i in range(5):
            y = pad + i * (h - 2 * pad) / 4
            c.create_line(pad, y, w - pad, y, fill="#2a2a3e", width=1)

        coords = []
        for i, v in enumerate(pts):
            coords += [sx(i), sy(v)]
        if len(coords) >= 4:
            c.create_line(*coords, fill=self.T.ACC, width=2, smooth=True)

        lx = sx(len(pts) - 1)
        ly = sy(pts[-1])
        c.create_oval(lx - 4, ly - 4, lx + 4, ly + 4,
                      fill=self.T.ACC2, outline="")
        c.create_text(w - 4, 4,   text=f"{latest:.4g}",
                      fill=self.T.ACC2, anchor="ne", font=("Consolas", 9))
        c.create_text(4, h - 4,   text=f"min {mn:.3g}",
                      fill=self.T.FG2,  anchor="sw", font=("Consolas", 8))
        c.create_text(w - 4, h - 4, text=f"max {mx:.3g}",
                      fill=self.T.FG2,  anchor="se", font=("Consolas", 8))
        c.create_text(w // 2, 6,  text=label,
                      fill=self.T.FG2,  anchor="n",  font=("Consolas", 8))

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # LOG
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    def _log(self, msg: str, tag: str = ""):
        ts   = time.strftime("%H:%M:%S")
        line = f"[{ts}]  {msg}\n"
        self._log_box.config(state="normal")
        # Keep log from growing too large
        lines = int(self._log_box.index("end-1c").split(".")[0])
        if lines > self.LOG_MAX:
            self._log_box.delete("1.0", "10.0")
        self._log_box.insert("end", line, tag)
        self._log_box.see("end")
        self._log_box.config(state="disabled")

    def _clear_log(self):
        self._log_box.config(state="normal")
        self._log_box.delete("1.0", "end")
        self._log_box.config(state="disabled")

    def _save_log(self):
        path = filedialog.asksaveasfilename(
            title="Save log",
            initialfile=f"estm_log_{time.strftime('%Y%m%d_%H%M%S')}.txt",
            defaultextension=".txt",
            filetypes=[("Text files", "*.txt"), ("All files", "*.*")])
        if not path:
            return
        try:
            with open(path, "w") as f:
                f.write(self._log_box.get("1.0", "end"))
            self._log(f"Log saved → {path}", "ok")
        except Exception as e:
            messagebox.showerror("Save error", str(e))

    def _status(self, msg: str):
        self._status_var.set(msg)

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # SCRIPT RUNNER
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    def _run_script_dialog(self):
        path = filedialog.askopenfilename(
            title="Run test script",
            filetypes=[("Python scripts", "*.py"), ("All files", "*.*")])
        if not path:
            return
        self._log(f"Running script: {path}", "info")
        eng = self.engine
        sym = self.symtab
        log = self._log

        def _read(name_or_addr, size=4, dtype="int/float"):
            s = sym.find(str(name_or_addr))
            if s:
                addr, size, dtype = s["address"], s["size"], s["type"]
            else:
                addr = int(str(name_or_addr), 16)
            data = eng.read_variable(addr, size)
            if data is None:
                log(f"READ {name_or_addr} FAILED", "err")
                return None
            val = interpret_value(data, dtype)
            log(f"READ   {name_or_addr} = {val}", "read")
            return val

        def _write(name_or_addr, value, size=4):
            s = sym.find(str(name_or_addr))
            if s:
                addr, size, dtype = s["address"], s["size"], s["type"]
            else:
                addr  = int(str(name_or_addr), 16)
                dtype = "int/float"
            try:
                data = value_to_bytes(str(value), dtype, size)
            except Exception:
                data = struct.pack("<f", float(value))
            ok = eng.write_variable(addr, data)
            log(f"WRITE  {name_or_addr} = {value}  → {'OK' if ok else 'FAIL'}",
                "write" if ok else "err")
            return ok

        try:
            with open(path) as f:
                code = f.read()
            exec(compile(code, path, "exec"), {
                "read":    _read,
                "write":   _write,
                "log":     log,
                "symtab":  sym,
                "sleep":   time.sleep,
            })
            self._log("Script finished", "ok")
        except Exception as e:
            self._log(f"Script error: {e}", "err")
            messagebox.showerror("Script error", str(e))


# ══════════════════════════════════════════════════════════════════════
#  ENTRY POINT
# ══════════════════════════════════════════════════════════════════════

def main():
    ap = argparse.ArgumentParser(
        description="ESTM  —  Embedded System Test & Monitoring  v2.0")
    ap.add_argument("--host",   default="192.168.62.135",
                    help="Raspberry Pi IP address  (default: 192.168.62.135)")
    ap.add_argument("--port",   type=int, default=5555,
                    help="TM Responder port  (default: 5555)")
    ap.add_argument("--symtab", metavar="CSV",
                    help="Path to symbol_table.csv  (auto-loaded on start)")
    args = ap.parse_args()

    root = tk.Tk()
    ESTMApp(root, host=args.host, port=args.port, symtab_path=args.symtab)
    root.mainloop()


if __name__ == "__main__":
    main()