#!/usr/bin/env python3
"""
=============================================================
  Symbol Table Generator for Raspberry Pi 4 (ARM GCC)
  - Auto-detects variables + real C types from your .c source
  - Uses ONLY readelf (no nm fallback needed)
  - No hardcoding of variable names or types
=============================================================
  Usage:
    python3 symtab_generator.py --elf my_program.elf --src main.c
    python3 symtab_generator.py --elf my_program.elf --src main.c --map my_program.map
    python3 symtab_generator.py --elf my_program.elf --src main.c --watch
=============================================================
"""

import argparse
import csv
import os
import re
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional


# ──────────────────────────────────────────────────────
#  Data model
# ──────────────────────────────────────────────────────
@dataclass
class Symbol:
    name:    str
    address: str        # hex string e.g. "0x200001A4"
    c_type:  str        # exact C type from source e.g. "volatile float"
    size:    int        # bytes (from ELF)
    section: str        # .data / .bss / .rodata …

    @property
    def address_int(self) -> int:
        try:
            return int(self.address, 16)
        except ValueError:
            return 0


# ──────────────────────────────────────────────────────
#  C source parser — extracts globals + real C types
#  No hardcoding: reads whatever is declared in your file
# ──────────────────────────────────────────────────────

# Covers most embedded C patterns:
#   volatile float Mtr_Speed = 0.0f;
#   static uint8_t Air_in_Flg;
#   int32_t error_code = -1;
#   bool system_ready;
#   unsigned int retry_count = 0;
#   const uint16_t MAX_TICKS = 1000;
C_GLOBAL_PATTERN = re.compile(
    r"""
    ^                                       # start of line
    (?P<qualifiers>
        (?:extern|static|volatile|const|    # optional qualifiers
           signed|unsigned)\s+
    )*
    (?P<base_type>
        uint8_t|uint16_t|uint32_t|uint64_t| # stdint types
        int8_t |int16_t |int32_t |int64_t |
        float|double|bool|char|             # primitives
        unsigned\s+int|signed\s+int|        # explicit sign
        unsigned\s+short|unsigned\s+long|
        unsigned\s+char|signed\s+char|
        unsigned\s+long\s+long|
        int|short|long|void
    )
    \s+
    (?:\*\s*)?                              # optional pointer
    (?P<name>[A-Za-z_][A-Za-z0-9_]*)       # variable name
    \s*
    (?:\[.*?\])?                            # optional array brackets
    \s*
    (?:=\s*[^;]+)?                          # optional initializer
    \s*;
    """,
    re.VERBOSE | re.MULTILINE
)


def parse_c_source(src_path: Path) -> Dict[str, str]:
    """
    Scan the .c file and return {variable_name: full_c_type_string}.
    Skips function-local variables (we only want file-scope globals/statics).
    No hardcoding — whatever is in the file is picked up automatically.
    """
    text = src_path.read_text(errors="replace")

    # Strip single-line and block comments so they don't confuse the parser
    text = re.sub(r"//[^\n]*", "", text)
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.DOTALL)

    # Remove everything inside function bodies to skip locals.
    # Simple brace-depth counter — good enough for typical embedded C.
    cleaned_lines = []
    depth = 0
    for line in text.splitlines():
        depth += line.count("{") - line.count("}")
        if depth == 0:
            cleaned_lines.append(line)
    global_text = "\n".join(cleaned_lines)

    found: Dict[str, str] = {}
    for m in C_GLOBAL_PATTERN.finditer(global_text):
        qualifiers = (m.group("qualifiers") or "").strip()
        base_type  = m.group("base_type").strip()
        name       = m.group("name").strip()

        # Build the full C type string as it appeared in source
        full_type = f"{qualifiers} {base_type}".strip() if qualifiers else base_type
        found[name] = full_type

    return found


# ──────────────────────────────────────────────────────
#  readelf-only ELF parser
# ──────────────────────────────────────────────────────
READELF_TOOLS = [
    "aarch64-linux-gnu-readelf",
    "arm-linux-gnueabihf-readelf",
    "arm-none-eabi-readelf",
    "readelf",                      # system default last
]


def find_readelf() -> str:
    """Find the first available readelf on this machine."""
    for tool in READELF_TOOLS:
        try:
            subprocess.run([tool, "--version"], capture_output=True, check=False)
            return tool
        except FileNotFoundError:
            continue
    print("[ERROR] No readelf found. Install binutils-arm-linux-gnueabihf (or aarch64 variant).")
    sys.exit(1)


def get_section_map(elf: Path, readelf: str) -> Dict[int, str]:
    """Return {section_index: section_name} by parsing 'readelf -S'."""
    result = subprocess.run(
        [readelf, "-S", "--wide", str(elf)],
        capture_output=True, text=True, check=False
    )
    mapping: Dict[int, str] = {}
    for line in result.stdout.splitlines():
        m = re.match(r"\s*\[\s*(\d+)\]\s+(\S+)", line)
        if m:
            mapping[int(m.group(1))] = m.group(2)
    return mapping


def parse_elf(elf_path: Path, wanted_names: Dict[str, str]) -> List[Symbol]:
    """
    Extract symbols from ELF using readelf only.
    wanted_names = {var_name: c_type} from parse_c_source().
    Only symbols that appear in wanted_names are kept.
    """
    readelf = find_readelf()
    section_map = get_section_map(elf_path, readelf)

    result = subprocess.run(
        [readelf, "-s", "--wide", str(elf_path)],
        capture_output=True, text=True, check=False
    )

    # readelf -s line format:
    #    Num:    Value  Size Type    Bind   Vis      Ndx Name
    #      3: 200001a4     4 OBJECT  GLOBAL DEFAULT    3 Mtr_Speed
    pattern = re.compile(
        r"^\s*\d+:\s+"
        r"([0-9a-fA-F]+)\s+"    # address
        r"(\d+)\s+"             # size
        r"(\w+)\s+"             # type  (OBJECT / FUNC / …)
        r"(\w+)\s+"             # bind  (GLOBAL / LOCAL / WEAK)
        r"\w+\s+"               # vis
        r"(\S+)\s+"             # Ndx   (section index or UND/ABS)
        r"(.+)$"                # name
    )

    symbols: List[Symbol] = []
    for line in result.stdout.splitlines():
        m = pattern.match(line)
        if not m:
            continue

        addr_hex, size_str, sym_type, bind, ndx, name = m.groups()
        name = name.strip()

        # Only keep OBJECT symbols (variables, not functions)
        if sym_type != "OBJECT":
            continue

        # Skip undefined / absolute / common symbols
        if ndx in ("UND", "ABS", "COM"):
            continue

        size = int(size_str)
        if size == 0:
            continue

        # Skip internal compiler symbols
        if name.startswith(("$", "__", "_ZT", "_ZN")):
            continue

        # ── Only keep variables found in the C source ────
        if name not in wanted_names:
            continue

        # Real address straight from the ELF
        real_address = f"0x{int(addr_hex, 16):08X}"

        # Section name from the ELF section header table
        try:
            section = section_map.get(int(ndx), f"sec_{ndx}")
        except ValueError:
            section = ndx

        # C type comes from source parse — not guessed from size
        c_type = wanted_names[name]

        symbols.append(Symbol(
            name=name,
            address=real_address,
            c_type=c_type,
            size=size,
            section=section,
        ))

    return sorted(symbols, key=lambda s: s.address_int)


# ──────────────────────────────────────────────────────
#  GCC .map file parser  (optional — enriches section names)
# ──────────────────────────────────────────────────────
def parse_map(map_path: Path) -> Dict[str, str]:
    """Return {symbol_name: section_name} from the linker map."""
    text = map_path.read_text(errors="replace")
    result: Dict[str, str] = {}
    current_section = "unknown"
    for line in text.splitlines():
        sec_m = re.match(r"^(\.[a-zA-Z_][a-zA-Z0-9_.]*)\s", line)
        if sec_m:
            current_section = sec_m.group(1)
        sym_m = re.match(
            r"^\s+0x[0-9a-fA-F]+\s+([A-Za-z_][A-Za-z0-9_]*)$", line
        )
        if sym_m:
            result[sym_m.group(1)] = current_section
    return result


def apply_map_sections(symbols: List[Symbol], map_sections: Dict[str, str]) -> List[Symbol]:
    """Patch section names using richer map info (e.g. .data.Mtr_Speed)."""
    for s in symbols:
        if s.name in map_sections:
            s.section = map_sections[s.name]
    return symbols


# ──────────────────────────────────────────────────────
#  Output writers
# ──────────────────────────────────────────────────────
def write_txt(symbols: List[Symbol], path: Path, elf_mtime: str, src_path: Path):
    header = (f"{'Name':<30}  {'Real Address':<14}  {'C Type':<30}  "
              f"{'Size':>6}  {'Section':<20}")
    sep    = (f"{'─'*30}  {'─'*14}  {'─'*30}  "
              f"{'─'*6}  {'─'*20}")
    with open(path, "w") as f:
        f.write("=" * 106 + "\n")
        f.write("  ESTM Symbol Table — Raspberry Pi 4 (ARM GCC)\n")
        f.write(f"  Source    : {src_path}\n")
        f.write(f"  Generated : {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
        f.write(f"  ELF mtime : {elf_mtime}  ← addresses valid for THIS build only\n")
        f.write("=" * 106 + "\n\n")
        f.write(header + "\n")
        f.write(sep    + "\n")
        for s in symbols:
            f.write(
                f"{s.name:<30}  {s.address:<14}  {s.c_type:<30}  "
                f"{s.size:>6}  {s.section:<20}\n"
            )
        f.write(f"\nTotal: {len(symbols)} symbols\n")
        f.write("\n⚠  Re-run after every recompile — addresses change each build.\n")
    print(f"[OK] TXT  → {path}")


def write_csv(symbols: List[Symbol], path: Path, src_path: Path):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Name", "Real_Address", "C_Type", "Size_bytes", "Section", "Source_File"])
        for s in symbols:
            w.writerow([s.name, s.address, s.c_type, s.size, s.section, str(src_path)])
    print(f"[OK] CSV  → {path}")


def write_estm_cfg(symbols: List[Symbol], path: Path):
    """INI-style config consumed directly by ESTM tool."""
    with open(path, "w") as f:
        f.write("# ESTM Variable Config\n")
        f.write(f"# Generated: {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
        f.write("# WARNING: Re-generate after every recompile!\n\n")
        for s in symbols:
            f.write(f"[{s.name}]\n")
            f.write(f"address = {s.address}\n")
            f.write(f"c_type  = {s.c_type}\n")
            f.write(f"size    = {s.size}\n\n")
    print(f"[OK] ESTM → {path}")


# ──────────────────────────────────────────────────────
#  Core runner
# ──────────────────────────────────────────────────────
def run(elf_path: Path, src_path: Path,
        map_path: Optional[Path], outdir: Path):

    # Step 1 — parse C source for variable names + real types (no hardcoding)
    print(f"\n[INFO] Scanning source : {src_path}")
    source_vars = parse_c_source(src_path)
    print(f"       Found {len(source_vars)} global/static variable(s) in source.")
    if not source_vars:
        print("[ERROR] No global variables found in source. Check the file path.")
        sys.exit(1)

    # Step 2 — extract real addresses from ELF (readelf only)
    print(f"[INFO] Reading ELF     : {elf_path}")
    symbols = parse_elf(elf_path, source_vars)
    print(f"       Matched {len(symbols)} symbol(s) with real addresses.")

    # Warn about variables declared in source but missing from ELF
    elf_names = {s.name for s in symbols}
    missing = set(source_vars) - elf_names
    if missing:
        print(f"[WARN] In source but not in ELF (maybe optimised away or local): "
              f"{', '.join(sorted(missing))}")

    # Step 3 — optionally enrich section names from .map file
    if map_path:
        print(f"[INFO] Reading map     : {map_path}")
        map_sections = parse_map(map_path)
        symbols = apply_map_sections(symbols, map_sections)

    if not symbols:
        print("[ERROR] No symbols extracted. Check ELF path and toolchain.")
        return

    elf_mtime = time.strftime(
        "%Y-%m-%d %H:%M:%S",
        time.localtime(elf_path.stat().st_mtime)
    )

    outdir.mkdir(parents=True, exist_ok=True)
    write_txt     (symbols, outdir / "symbol_table.txt", elf_mtime, src_path)
    write_csv     (symbols, outdir / "symbol_table.csv", src_path)
    write_estm_cfg(symbols, outdir / "estm_vars.cfg")
    print(f"\n✓  {len(symbols)} symbols written  |  ELF built at {elf_mtime}\n")


# ──────────────────────────────────────────────────────
#  Watch mode — auto-regenerate when ELF changes
# ──────────────────────────────────────────────────────
def watch_mode(elf_path: Path, src_path: Path,
               map_path: Optional[Path], outdir: Path):
    print(f"[WATCH] Monitoring {elf_path} — regenerates on every recompile.")
    print("        Press Ctrl+C to stop.\n")
    last_mtime = 0.0
    while True:
        try:
            mtime = elf_path.stat().st_mtime if elf_path.exists() else 0.0
            if mtime != last_mtime and mtime > 0:
                last_mtime = mtime
                print(f"\n[CHANGE DETECTED] {time.strftime('%H:%M:%S')}")
                run(elf_path, src_path, map_path, outdir)
            time.sleep(1)
        except KeyboardInterrupt:
            print("\n[WATCH] Stopped.")
            break


# ──────────────────────────────────────────────────────
#  CLI
# ──────────────────────────────────────────────────────
def main():
    p = argparse.ArgumentParser(
        description="Extract real symbol addresses from a compiled Raspberry Pi 4 ELF",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  python3 symtab_generator.py --elf build/main.elf --src src/main.c
  python3 symtab_generator.py --elf build/main.elf --src src/main.c --map build/main.map
  python3 symtab_generator.py --elf build/main.elf --src src/main.c --watch
        """
    )
    p.add_argument("--elf",    metavar="FILE", required=True,
                   help="Path to compiled ELF binary (required)")
    p.add_argument("--src",    metavar="FILE", required=True,
                   help="Path to main C source file (variables + types auto-detected from here)")
    p.add_argument("--map",    metavar="FILE",
                   help="Path to GCC linker .map file (optional, improves section names)")
    p.add_argument("--outdir", metavar="DIR", default="./symtab_out",
                   help="Output directory (default: ./symtab_out)")
    p.add_argument("--watch",  action="store_true",
                   help="Watch ELF and auto-regenerate on every recompile")
    args = p.parse_args()

    elf_path = Path(args.elf)
    src_path = Path(args.src)
    map_path = Path(args.map) if args.map else None
    outdir   = Path(args.outdir)

    if not elf_path.exists():
        print(f"[ERROR] ELF not found: {elf_path}")
        sys.exit(1)
    if not src_path.exists():
        print(f"[ERROR] Source file not found: {src_path}")
        sys.exit(1)

    if args.watch:
        watch_mode(elf_path, src_path, map_path, outdir)
    else:
        run(elf_path, src_path, map_path, outdir)


if __name__ == "__main__":
    main()
