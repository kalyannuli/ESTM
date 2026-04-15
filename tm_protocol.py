"""
tm_protocol.py  —  TM (Test & Monitor) Protocol  —  PC side
=============================================================
Packet format (little-endian):

Command (Test PC → Embedded System):
  ┌────────┬────────┬──────────┬────────────┬────────────────┐
  │ MAGIC  │ CMD_ID │ ADDRESS  │ NUM_BYTES  │ [PAYLOAD]      │
  │  2 B   │  2 B   │   4 B    │    4 B     │  variable      │
  └────────┴────────┴──────────┴────────────┴────────────────┘

Response (Embedded System → Test PC):
  ┌────────┬────────┬──────────┬────────────┬────────┐
  │ MAGIC  │ CMD_ID │ ADDRESS  │ NUM_BYTES  │  DATA  │
  │  2 B   │  2 B   │   4 B    │    4 B     │  N B   │
  └────────┴────────┴──────────┴────────────┴────────┘

MAGIC      = 0xABCD
CMD_READ   = 0x0001   one-shot memory read
CMD_WRITE  = 0x0002   memory write
CMD_CREAD  = 0x0003   continuous read (extra 4B = interval_ms)
CMD_STOP   = 0x0004   stop continuous read

Status in response DATA[0] for WRITE:
  0x00 OK | 0x01 BAD_ADDRESS | 0x02 BAD_LENGTH | 0x03 WRITE_PROTECTED
"""

import struct
from dataclasses import dataclass, field
from typing import Optional

# ── Constants ─────────────────────────────────────────────────────────
MAGIC       = 0xABCD
CMD_READ    = 0x0001
CMD_WRITE   = 0x0002
CMD_CREAD   = 0x0003
CMD_STOP    = 0x0004

STATUS_OK       = 0x00
STATUS_BAD_ADDR = 0x01
STATUS_BAD_LEN  = 0x02
STATUS_WR_PROT  = 0x03

HEADER_FMT  = "<HHII"   # magic, cmd_id, address, num_bytes
HEADER_SIZE = struct.calcsize(HEADER_FMT)   # 12 bytes


# ── Packet dataclass ──────────────────────────────────────────────────
@dataclass
class TmPacket:
    cmd_id:      int
    address:     int
    num_bytes:   int
    data:        bytes = field(default=b"")
    interval_ms: int   = field(default=0)


# ── Encoding (PC side) ────────────────────────────────────────────────

def encode_read(address: int, num_bytes: int) -> bytes:
    """Build a READ command packet."""
    return struct.pack(HEADER_FMT, MAGIC, CMD_READ, address, num_bytes)


def encode_write(address: int, data: bytes) -> bytes:
    """Build a WRITE command packet."""
    return struct.pack(HEADER_FMT, MAGIC, CMD_WRITE, address, len(data)) + data


def encode_cread(address: int, num_bytes: int, interval_ms: int = 200) -> bytes:
    """Build a Continuous READ command packet."""
    hdr      = struct.pack(HEADER_FMT, MAGIC, CMD_CREAD, address, num_bytes)
    interval = struct.pack("<I", interval_ms)
    return hdr + interval


def encode_stop() -> bytes:
    """Tell embedded system to stop continuous read."""
    return struct.pack(HEADER_FMT, MAGIC, CMD_STOP, 0, 0)


# ── Decoding ──────────────────────────────────────────────────────────

def decode_packet(raw: bytes) -> Optional[TmPacket]:
    """
    Decode a raw byte buffer into a TmPacket.
    Returns None if the packet is malformed.
    """
    if not raw or len(raw) < HEADER_SIZE:
        return None

    magic, cmd_id, address, num_bytes = struct.unpack_from(HEADER_FMT, raw)

    if magic != MAGIC:
        return None

    payload = raw[HEADER_SIZE:]

    if cmd_id == CMD_CREAD:
        iv = struct.unpack_from("<I", payload)[0] if len(payload) >= 4 else 0
        return TmPacket(cmd_id=cmd_id, address=address,
                        num_bytes=num_bytes, interval_ms=iv)

    return TmPacket(cmd_id=cmd_id, address=address,
                    num_bytes=num_bytes, data=payload)


def decode_response(raw: bytes) -> Optional[TmPacket]:
    """Decode a response from the embedded system."""
    return decode_packet(raw)


def build_response(cmd_id: int, address: int, data: bytes) -> bytes:
    """Build a response packet (used by TM Responder on embedded side)."""
    return struct.pack(HEADER_FMT, MAGIC, cmd_id, address, len(data)) + data


# ── Value interpretation ──────────────────────────────────────────────

def interpret_value(data: bytes, data_type: str) -> str:
    """Convert raw bytes to a human-readable value based on C type."""
    if not data:
        return "?"
    try:
        dt = data_type.lower()
        if "bool" in dt or "char" in dt:
            return str(data[0])
        elif "short" in dt:
            return str(struct.unpack_from("<h", data)[0])
        elif "float" in dt:
            return f"{struct.unpack_from('<f', data)[0]:.4f}"
        elif "double" in dt:
            return f"{struct.unpack_from('<d', data)[0]:.6f}"
        elif "int" in dt:
            return str(struct.unpack_from("<i", data)[0])
        else:
            return "0x" + data.hex().upper()
    except Exception:
        return "0x" + data.hex().upper()


def value_to_bytes(value_str: str, dtype: str, size: int) -> bytes:
    """Convert a string value to bytes based on C type and size."""
    dt = dtype.lower()
    if "float" in dt:
        return struct.pack("<f", float(value_str))
    elif "double" in dt:
        return struct.pack("<d", float(value_str))
    else:
        return int(value_str, 0).to_bytes(size, "little", signed=True)


def numeric_value(data: bytes, dtype: str) -> Optional[float]:
    """Return a float for charting/delta calculations, None on error."""
    if not data:
        return None
    try:
        dt = dtype.lower()
        if "float" in dt:
            return float(struct.unpack_from("<f", data)[0])
        elif "double" in dt:
            return float(struct.unpack_from("<d", data)[0])
        elif "bool" in dt or "char" in dt:
            return float(data[0])
        elif "short" in dt:
            return float(struct.unpack_from("<h", data)[0])
        else:
            return float(struct.unpack_from("<i", data)[0])
    except Exception:
        return None


# ── Helpers ───────────────────────────────────────────────────────────

def cmd_name(cmd_id: int) -> str:
    names = {CMD_READ: "READ", CMD_WRITE: "WRITE",
             CMD_CREAD: "CREAD", CMD_STOP: "STOP"}
    return names.get(cmd_id, f"UNKNOWN(0x{cmd_id:04X})")


def status_name(status: int) -> str:
    names = {STATUS_OK: "OK", STATUS_BAD_ADDR: "BAD_ADDR",
             STATUS_BAD_LEN: "BAD_LEN",  STATUS_WR_PROT: "WR_PROT"}
    return names.get(status, f"UNKNOWN(0x{status:02X})")