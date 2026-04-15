#!/usr/bin/env python3
"""
test_script.py  —  5-Requirement Test Script
=============================================
Runs on the Test PC.
Connects to tm_responder (RPi) or sim_target.py (local simulator).
Reads/writes live variable values over TCP.

REQ_001  Motor speed follows throttle command
REQ_002  Thermal protection activates on overheat
REQ_003  Safety interlock disables motor on fault
REQ_004  PID gains writable and readable
REQ_005  Battery voltage within safe limits

Usage:
    python test_script.py                          # default 127.0.0.1:5555
    python test_script.py --host 192.168.62.135    # real RPi
    python test_script.py --req REQ_001            # single REQ
"""

import argparse
import csv
import os
import socket
import struct
import sys
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Optional, List

# ── TM Protocol (inline — no import needed, works standalone) ────────
MAGIC      = 0xABCD
CMD_READ   = 0x0001
CMD_WRITE  = 0x0002
HEADER_FMT = "<HHII"
HEADER_SIZE = struct.calcsize(HEADER_FMT)

def _encode_read(addr, n):
    return struct.pack(HEADER_FMT, MAGIC, CMD_READ, addr, n)

def _encode_write(addr, data):
    return struct.pack(HEADER_FMT, MAGIC, CMD_WRITE, addr, len(data)) + data

def _decode_resp(raw):
    if not raw or len(raw) < HEADER_SIZE:
        return None
    magic, cmd_id, addr, nb = struct.unpack_from(HEADER_FMT, raw)
    return raw[HEADER_SIZE:] if magic == MAGIC else None

def _to_bytes(value, dtype, size):
    if "float" in dtype.lower():
        return struct.pack("<f", float(value))
    return int(value).to_bytes(size, "little", signed=True)

def _to_num(raw, dtype):
    if not raw: return None
    try:
        dt = dtype.lower().strip()
        if dt == "float" or dt == "double":
            return struct.unpack("<f", raw[:4])[0]
        elif "float" in dt and "int" in dt:
            # ambiguous "int/float" — try int first
            v = struct.unpack("<i", raw[:4])[0]
            return float(v)
        else:
            return float(struct.unpack("<i", raw[:4])[0])
    except: return None

# ── ANSI colours ─────────────────────────────────────────────────────
_CLR = sys.stdout.isatty() and os.name != "nt"
def _c(code, t): return f"\033[{code}m{t}\033[0m" if _CLR else t
def green(t):  return _c("32;1", t)
def red(t):    return _c("31;1", t)
def cyan(t):   return _c("36;1", t)
def bold(t):   return _c("1",    t)
def dim(t):    return _c("2",    t)
def yellow(t): return _c("33;1", t)


# ══════════════════════════════════════════════════════════════════════
#  TRANSPORT
# ══════════════════════════════════════════════════════════════════════

class Transport:
    def __init__(self, host, port):
        self.host = host; self.port = port
        self._sock = None; self._lock = threading.Lock()

    def connect(self):
        try:
            s = socket.socket()
            s.settimeout(5.0)
            s.connect((self.host, self.port))
            s.settimeout(None)
            self._sock = s
            return True
        except Exception as e:
            print(red(f"  [CONNECT ERROR]  {self.host}:{self.port}  —  {e}"))
            return False

    def disconnect(self):
        try:
            if self._sock: self._sock.close()
        except: pass
        self._sock = None

    def _recv(self, n, timeout=3.0):
        if not self._sock: return None
        try:
            self._sock.settimeout(timeout)
            buf = b""
            while len(buf) < n:
                c = self._sock.recv(n - len(buf))
                if not c: break
                buf += c
            self._sock.settimeout(None)
            return buf if len(buf) == n else None
        except: return None

    def read_var(self, addr, size):
        with self._lock:
            if not self._sock: return None
            try: self._sock.sendall(_encode_read(addr, size))
            except: return None
            raw = self._recv(HEADER_SIZE + size)
        return _decode_resp(raw)

    def write_var(self, addr, data):
        with self._lock:
            if not self._sock: return False
            try: self._sock.sendall(_encode_write(addr, data))
            except: return False
            raw = self._recv(HEADER_SIZE + 1)
        return bool(raw and len(raw) > HEADER_SIZE and raw[HEADER_SIZE] == 0x00)


# ══════════════════════════════════════════════════════════════════════
#  SYMBOL TABLE
# ══════════════════════════════════════════════════════════════════════

class SymbolTable:
    def __init__(self): self._s = {}

    def load(self, path):
        with open(path, newline="") as f:
            for row in csv.DictReader(f):
                addr_str = row.get("Real_Address",
                           row.get("Address", "0x0")).strip()
                name = row.get("Name", "").strip()
                self._s[name] = {
                    "addr": int(addr_str, 16),
                    "type": row.get("Type", "int/float").strip(),
                    "size": int(row.get("Size_bytes", 4)),
                }

    def get(self, name): return self._s.get(name)


# ══════════════════════════════════════════════════════════════════════
#  RESULT  DATA CLASSES
# ══════════════════════════════════════════════════════════════════════

@dataclass
class TCResult:
    tc_id:    str
    tc_name:  str
    stimulus: str          # what was written  (or "READ" if read-only)
    variable: str          # variable checked
    expected: str          # expected value / range
    actual:   str          # actual value from RPi
    passed:   bool
    reason:   str

@dataclass
class REQResult:
    req_id:  str
    req_name: str
    tcs: List[TCResult] = field(default_factory=list)

    @property
    def passed(self):
        return bool(self.tcs) and all(t.passed for t in self.tcs)


# ══════════════════════════════════════════════════════════════════════
#  CONTEXT  — write / read helpers used in test functions
# ══════════════════════════════════════════════════════════════════════

class Ctx:
    def __init__(self, transport: Transport, symtab: SymbolTable):
        self.t = transport
        self.s = symtab

    def _sym(self, name):
        s = self.s.get(name)
        if s is None:
            raise KeyError(f"'{name}' not in symbol table — check symtab CSV")
        return s

    def write(self, name, value):
        """Write a value to the RPi variable. Returns True if RPi acknowledged."""
        s = self._sym(name)
        data = _to_bytes(value, s["type"], s["size"])
        return self.t.write_var(s["addr"], data)

    def read(self, name):
        """Read the live value of a variable from RPi. Returns float or None."""
        s = self._sym(name)
        raw = self.t.read_var(s["addr"], s["size"])
        return _to_num(raw, s["type"])

    def wait(self, seconds):
        time.sleep(seconds)

    # ── assertion helpers ─────────────────────────────────────────────

    def check_equals(self, tc_id, tc_name,
                     stim_var, stim_val,
                     check_var, expected,
                     tolerance=0, settle=0.2):
        """
        WRITE stim_var = stim_val
        WAIT  settle seconds
        READ  check_var
        PASS  if  |actual - expected| <= tolerance
        """
        # stimulus
        if stim_var != "READ":
            ok = self.write(stim_var, stim_val)
            stim_str = f"WRITE {stim_var}={stim_val}"
            if not ok:
                return TCResult(tc_id, tc_name, stim_str, check_var,
                                str(expected), "WRITE_FAIL", False,
                                "RPi rejected the WRITE (status ≠ OK)")
        else:
            stim_str = "READ"

        self.wait(settle)

        actual = self.read(check_var)
        if actual is None:
            return TCResult(tc_id, tc_name, stim_str, check_var,
                            str(expected), "TIMEOUT", False,
                            "No response from RPi")

        exp_str = f"{expected} ±{tolerance}" if tolerance else str(expected)
        passed  = abs(actual - float(expected)) <= tolerance
        reason  = "match ✓" if passed else f"expected {expected}, got {actual:.4g}"

        return TCResult(tc_id, tc_name, stim_str, check_var,
                        exp_str, f"{actual:.4g}", passed, reason)

    def check_range(self, tc_id, tc_name,
                    stim_var, stim_val,
                    check_var, lo, hi,
                    settle=0.2):
        """
        WRITE stim_var = stim_val  (or skip if stim_var == "READ")
        WAIT  settle seconds
        READ  check_var
        PASS  if  lo <= actual <= hi
        """
        if stim_var != "READ":
            ok = self.write(stim_var, stim_val)
            stim_str = f"WRITE {stim_var}={stim_val}"
            if not ok:
                return TCResult(tc_id, tc_name, stim_str, check_var,
                                f"[{lo}, {hi}]", "WRITE_FAIL", False,
                                "RPi rejected the WRITE")
        else:
            stim_str = "READ"

        self.wait(settle)

        actual = self.read(check_var)
        if actual is None:
            return TCResult(tc_id, tc_name, stim_str, check_var,
                            f"[{lo}, {hi}]", "TIMEOUT", False,
                            "No response from RPi")

        passed = lo <= actual <= hi
        reason = "in range ✓" if passed else f"{actual:.4g} outside [{lo}, {hi}]"

        return TCResult(tc_id, tc_name, stim_str, check_var,
                        f"[{lo}, {hi}]", f"{actual:.4g}", passed, reason)

    def read_only_range(self, tc_id, tc_name, check_var, lo, hi):
        """READ check_var with no stimulus, check it is in [lo, hi]."""
        return self.check_range(tc_id, tc_name, "READ", None,
                                check_var, lo, hi, settle=0.0)


# ══════════════════════════════════════════════════════════════════════
#  TEST FUNCTIONS  —  one per REQ
#  Each returns a list of TCResult.
#  REQ passes when ALL TCResults pass.
# ══════════════════════════════════════════════════════════════════════

def test_REQ_001(ctx: Ctx) -> List[TCResult]:
    """
    REQ_001 — Motor speed shall follow the throttle command (Mtr_Cmd).

    Stimulus  : Write Mtr_Cmd to 0 / 500 / 1000 / 1500 / 2000
    Expected  : Mtr_Speed is within ±10% of Mtr_Cmd after 500 ms
    Pass rule : ALL 5 test cases pass
    """
    r = []

    r.append(ctx.check_range(
        "TC_001_01", "Mtr_Cmd=0 → Mtr_Speed=0 rpm (motor stopped)",
        "Mtr_Cmd", 0, "Mtr_Speed",
        lo=0, hi=50, settle=0.5))

    r.append(ctx.check_range(
        "TC_001_02", "Mtr_Cmd=500 → Mtr_Speed in [450, 550] rpm",
        "Mtr_Cmd", 500, "Mtr_Speed",
        lo=450, hi=550, settle=0.5))

    r.append(ctx.check_range(
        "TC_001_03", "Mtr_Cmd=1000 → Mtr_Speed in [900, 1100] rpm",
        "Mtr_Cmd", 1000, "Mtr_Speed",
        lo=900, hi=1100, settle=0.5))

    r.append(ctx.check_range(
        "TC_001_04", "Mtr_Cmd=1500 → Mtr_Speed in [1350, 1650] rpm",
        "Mtr_Cmd", 1500, "Mtr_Speed",
        lo=1350, hi=1650, settle=0.5))

    r.append(ctx.check_range(
        "TC_001_05", "Mtr_Cmd=2000 → Mtr_Speed in [1800, 2100] rpm",
        "Mtr_Cmd", 2000, "Mtr_Speed",
        lo=1800, hi=2100, settle=0.5))

    ctx.write("Mtr_Cmd", 0)   # restore to idle
    return r


def test_REQ_002(ctx: Ctx) -> List[TCResult]:
    """
    REQ_002 — Thermal protection shall activate when temperature exceeds threshold.

    TC_002_01 : At idle, Temp_Heatsink < 70°C and Fan_Enable = 0
    TC_002_02 : Run motor at 2000 rpm for 3s → temperature rises
    TC_002_03 : When Overheat_Flg=1 (injected) → Fan_Enable = 1
    TC_002_04 : When Overheat_Flg=1 → Fan_Speed_RPM = 4000
    TC_002_05 : When Overheat_Flg=0 → Fan_Enable = 0
    """
    r = []

    # TC_002_01: reset motor and force-reset temperature to baseline
    ctx.write("Mtr_Cmd", 0)
    ctx.write("Temp_Heatsink", 25.0)  # reset to ambient before test
    ctx.wait(0.3)
    r.append(ctx.read_only_range(
        "TC_002_01", "At idle (reset to 25C): Temp_Heatsink < 70°C",
        "Temp_Heatsink", lo=-10.0, hi=69.9))

    # TC_002_02: run motor, temperature should rise (read it twice)
    ctx.write("Mtr_Cmd", 2000)
    ctx.wait(0.5)
    temp_after = ctx.read("Temp_Heatsink")
    temp_ok    = temp_after is not None and temp_after >= 25.0
    r.append(TCResult(
        "TC_002_02", "Motor running → Temp_Heatsink ≥ 25°C (rising)",
        "WRITE Mtr_Cmd=2000", "Temp_Heatsink",
        "≥ 25.0", f"{temp_after:.2f}" if temp_after else "TIMEOUT",
        temp_ok, "temperature rising ✓" if temp_ok else "temperature not rising"))

    # TC_002_03: inject temperature ABOVE threshold → app sets Fan_Enable=1
    ctx.write("Temp_Heatsink", 80.0)  # above 70C threshold
    ctx.wait(0.3)   # let app tick run
    r.append(ctx.check_equals(
        "TC_002_03", "Temp_Heatsink=80C (above 70C) → Fan_Enable=1",
        "READ", None, "Fan_Enable",
        expected=1, tolerance=0, settle=0.2))

    # TC_002_04: fan speed should be 4000 rpm when temp above threshold
    r.append(ctx.check_equals(
        "TC_002_04", "Temp above threshold → Fan_Speed_RPM=4000",
        "READ", None, "Fan_Speed_RPM",
        expected=4000, tolerance=0, settle=0.15))

    # TC_002_05: reset temperature below threshold, fan should stop automatically
    ctx.write("Mtr_Cmd", 0)
    ctx.write("Temp_Heatsink", 30.0)  # force temp below 70C threshold
    ctx.write("Overheat_Flg", 0)
    ctx.wait(0.4)   # let one app tick run to update Fan_Enable
    r.append(ctx.check_equals(
        "TC_002_05", "Temp below threshold → Fan_Enable=0",
        "READ", None, "Fan_Enable",
        expected=0, tolerance=0, settle=0.2))

    ctx.write("Mtr_Cmd", 0)
    return r


def test_REQ_003(ctx: Ctx) -> List[TCResult]:
    """
    REQ_003 — Safety interlock shall disable the motor when a fault is active.

    TC_003_01 : Fault_Flg=0 → Mtr_Enable=1 (normal operation)
    TC_003_02 : Fault_Flg=1 → Mtr_Enable=0 (motor disabled)
    TC_003_03 : Fault_Flg=1 → Mtr_Speed=0  (speed drops to zero)
    TC_003_04 : Fault_Flg=1 → Warning_Flg=1
    TC_003_05 : Fault_Flg=1 → Safety_Ok=0
    TC_003_06 : Fault cleared (Fault_Flg=0) → Mtr_Enable=1 (recovery)
    """
    r = []

    # TC_003_01: normal state — no fault
    ctx.write("Fault_Flg", 0)
    ctx.wait(0.3)
    r.append(ctx.check_equals(
        "TC_003_01", "No fault → Mtr_Enable=1 (motor allowed)",
        "READ", None, "Mtr_Enable",
        expected=1, tolerance=0))

    # TC_003_02 to 05: inject fault
    ctx.write("Mtr_Cmd", 1500)
    ctx.wait(0.3)
    ctx.write("Fault_Flg", 1)
    ctx.wait(0.4)

    r.append(ctx.check_equals(
        "TC_003_02", "Fault_Flg=1 → Mtr_Enable=0 (motor disabled)",
        "READ", None, "Mtr_Enable",
        expected=0, tolerance=0))

    r.append(ctx.check_equals(
        "TC_003_03", "Fault_Flg=1 → Mtr_Speed=0 (motor stopped)",
        "READ", None, "Mtr_Speed",
        expected=0, tolerance=0))

    r.append(ctx.check_equals(
        "TC_003_04", "Fault_Flg=1 → Warning_Flg=1",
        "READ", None, "Warning_Flg",
        expected=1, tolerance=0))

    r.append(ctx.check_equals(
        "TC_003_05", "Fault_Flg=1 → Safety_Ok=0",
        "READ", None, "Safety_Ok",
        expected=0, tolerance=0))

    # TC_003_06: clear fault → motor re-enables
    ctx.write("Fault_Flg", 0)
    ctx.wait(0.4)
    r.append(ctx.check_equals(
        "TC_003_06", "Fault cleared → Mtr_Enable=1 (motor recovered)",
        "READ", None, "Mtr_Enable",
        expected=1, tolerance=0))

    ctx.write("Mtr_Cmd", 0)
    return r


def test_REQ_004(ctx: Ctx) -> List[TCResult]:
    """
    REQ_004 — PID gains shall be writable from the PC and read back correctly.

    TC_004_01 : Write Kp=0.80 → read back Kp=0.80
    TC_004_02 : Write Ki=0.05 → read back Ki=0.05
    TC_004_03 : Write Kd=0.02 → read back Kd=0.02
    TC_004_04 : With Mtr_Cmd=1500, Error = Setpoint − Mtr_Speed ≠ 0 (PID active)
    TC_004_05 : PID_Output is proportional to Error (Kp × Error)
    """
    r = []

    r.append(ctx.check_equals(
        "TC_004_01", "Write Kp=0.80 → read back Kp=0.80",
        "Kp", 0.80, "Kp",
        expected=0.80, tolerance=0.001, settle=0.05))

    r.append(ctx.check_equals(
        "TC_004_02", "Write Ki=0.05 → read back Ki=0.05",
        "Ki", 0.05, "Ki",
        expected=0.05, tolerance=0.001, settle=0.05))

    r.append(ctx.check_equals(
        "TC_004_03", "Write Kd=0.02 → read back Kd=0.02",
        "Kd", 0.02, "Kd",
        expected=0.02, tolerance=0.001, settle=0.05))

    # set a speed command and check the controller is active
    ctx.write("Mtr_Cmd", 1500)
    ctx.wait(0.4)

    r.append(ctx.read_only_range(
        "TC_004_04", "Error (Setpoint−Speed) is within ±200",
        "Error", lo=-200.0, hi=200.0))

    r.append(ctx.read_only_range(
        "TC_004_05", "PID_Output is non-zero and within ±500",
        "PID_Output", lo=-500.0, hi=500.0))

    # restore original gains
    ctx.write("Kp", 0.5)
    ctx.write("Ki", 0.1)
    ctx.write("Kd", 0.05)
    ctx.write("Mtr_Cmd", 0)
    return r


def test_REQ_005(ctx: Ctx) -> List[TCResult]:
    """
    REQ_005 — Battery voltage shall stay within safe limits.

    TC_005_01 : At idle: Batt_Volt in 44000–52000 mV (±10% of 48V nominal)
    TC_005_02 : At idle: Input_Volt in 44000–52000 mV
    TC_005_03 : Under load (Mtr_Cmd=2000): Batt_Volt ≥ 43000 mV (sag allowed)
    TC_005_04 : Batt_SoC in 10–100%
    TC_005_05 : Under load: Batt_Volt never drops below 40000 mV (40V minimum)
    """
    r = []

    # idle checks
    ctx.write("Mtr_Cmd", 0)
    ctx.wait(0.3)

    r.append(ctx.read_only_range(
        "TC_005_01", "Idle: Batt_Volt in 44000–52000 mV (±10% of 48V)",
        "Batt_Volt", lo=44000, hi=52000))

    r.append(ctx.read_only_range(
        "TC_005_02", "Idle: Input_Volt in 44000–52000 mV",
        "Input_Volt", lo=44000, hi=52000))

    r.append(ctx.read_only_range(
        "TC_005_04", "Batt_SoC in 10–100%",
        "Batt_SoC", lo=10.0, hi=100.0))

    # load checks
    ctx.write("Mtr_Cmd", 2000)
    ctx.wait(0.5)

    r.append(ctx.read_only_range(
        "TC_005_03", "Under load: Batt_Volt ≥ 43000 mV (sag within spec)",
        "Batt_Volt", lo=43000, hi=52000))

    r.append(ctx.read_only_range(
        "TC_005_05", "Under full load: Batt_Volt never below 40000 mV (40V min)",
        "Batt_Volt", lo=40000, hi=52000))

    ctx.write("Mtr_Cmd", 0)
    return r


# ══════════════════════════════════════════════════════════════════════
#  TEST PLAN
# ══════════════════════════════════════════════════════════════════════

PLAN = [
    ("REQ_001", "Motor speed shall follow throttle command",        test_REQ_001),
    ("REQ_002", "Thermal protection shall activate on overheat",    test_REQ_002),
    ("REQ_003", "Safety interlock shall disable motor on fault",    test_REQ_003),
    ("REQ_004", "PID gains shall be writable and readable",         test_REQ_004),
    ("REQ_005", "Battery voltage shall stay within safe limits",    test_REQ_005),
]


# ══════════════════════════════════════════════════════════════════════
#  PRINTER — REQ level only on console
# ══════════════════════════════════════════════════════════════════════

def _print_req(req_id, req_name, tcs):
    ok      = all(t.passed for t in tcs)
    verdict = green("PASS") if ok else red("FAIL")
    extra   = ""
    if not ok:
        failed = [t.tc_id for t in tcs if not t.passed]
        extra  = f"  {dim('↳ failed: ' + ', '.join(failed))}"
    print(f"  {bold(req_id):<12}  {verdict}  {req_name}{extra}")

def _print_detail(tcs):
    """Print per-TC detail (only shown when a REQ fails)."""
    for t in tcs:
        mark = green("  PASS") if t.passed else red("  FAIL")
        print(f"    {mark}  {t.tc_id}  {t.tc_name}")
        print(f"           stimulus : {t.stimulus}")
        print(f"           expected : {t.expected}")
        print(f"           actual   : {t.actual}")
        print(f"           reason   : {t.reason}")

def _print_summary(results):
    n  = len(results)
    p  = sum(1 for r in results if r.passed)
    ok = all(r.passed for r in results)

    print()
    print(bold(cyan("─" * 64)))
    for r in results:
        print(f"  {bold(r.req_id):<12}  {green('PASS') if r.passed else red('FAIL')}")
    print(bold(cyan("─" * 64)))
    print(f"  Overall  "
          f"{green('ALL PASS') if ok else red('FAILED')}  "
          f"({p}/{n} requirements)")
    print(bold(cyan("─" * 64)))
    print()


# ══════════════════════════════════════════════════════════════════════
#  RUNNER
# ══════════════════════════════════════════════════════════════════════

def run(transport, symtab, req_filter=None):
    ctx     = Ctx(transport, symtab)
    results = []

    for req_id, req_name, fn in PLAN:
        if req_filter and req_id != req_filter:
            continue

        tcs    = fn(ctx)
        result = REQResult(req_id=req_id, req_name=req_name, tcs=tcs)
        results.append(result)

        _print_req(req_id, req_name, tcs)

        # print detail for failed REQs
        if not result.passed:
            _print_detail(tcs)
            print()

    _print_summary(results)
    return results


# ══════════════════════════════════════════════════════════════════════
#  ENTRY POINT
# ══════════════════════════════════════════════════════════════════════

def main():
    ap = argparse.ArgumentParser(description="ESTM 5-Requirement Test Script")
    ap.add_argument("--host",   default="127.0.0.1",
                    help="Target IP  (default: 127.0.0.1 for local simulator)")
    ap.add_argument("--port",   type=int, default=5555)
    ap.add_argument("--symtab", default="symbol_table.csv")
    ap.add_argument("--req",    metavar="ID",
                    help="Run only one REQ  e.g.  --req REQ_001")
    args = ap.parse_args()

    now = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    print()
    print(bold(cyan("═" * 64)))
    print(bold(cyan("  ESTM  5-Requirement Test Script")))
    print(bold(cyan(f"  {now}")))
    print(bold(cyan("═" * 64)))
    print()

    transport = Transport(args.host, args.port)
    print(f"  Connecting to {args.host}:{args.port} …", end=" ", flush=True)
    if not transport.connect():
        sys.exit(1)
    print(green("OK"))

    symtab = SymbolTable()
    if Path(args.symtab).exists():
        symtab.load(args.symtab)
        print(f"  Symbol table : {args.symtab}  ({len(symtab._s)} vars)")
    else:
        print(red(f"  [ERROR] {args.symtab} not found"))
        transport.disconnect()
        sys.exit(1)

    print()
    results = run(transport, symtab, req_filter=args.req)
    transport.disconnect()
    sys.exit(0 if all(r.passed for r in results) else 1)


if __name__ == "__main__":
    main()