#!/usr/bin/env python3
"""Replay historical proxy logs or synthesize/mutate fake device byte streams.

Reuses scripts/com_proxy.py parsers directly (no duplicated MSP/CRSF CRC logic).
Targets:
  - proxy   : feed chunks into real StreamFrameTracker + ProtocolFrameStream
  - hex     : print space-separated hex lines (one chunk per line)
  - raw     : write raw bytes directly to stdout
  - c-array : emit a C uint8_t[] fixture ready for host GoogleTest suites
"""

import argparse
from collections import Counter
from dataclasses import dataclass
import json
import os
import random
import re
import struct
import sys
from typing import List, Optional, Sequence, Tuple

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import com_proxy  # noqa: E402

HEADER_RE = re.compile(r"^\[(\d{2}):(\d{2}):(\d{2})\.(\d{3})\]\s+\[(TX|RX)\b([^\]]*)\]")
HEX_LINE_RE = re.compile(r"^\s*HEX\s*:\s*([0-9A-Fa-f\s]+)\s*$")


@dataclass(frozen=True)
class ByteChunk:
    time_ms: float
    direction: str  # "RX" or "TX"
    data: bytes


def _hms_ms(h: str, m: str, s: str, ms: str) -> float:
    return ((int(h) * 3600) + (int(m) * 60) + int(s)) * 1000.0 + int(ms)


def parse_hex_bytes(text: str) -> bytes:
    cleaned = text.strip()
    if not cleaned:
        return b""
    try:
        return bytes.fromhex(cleaned)
    except ValueError as exc:
        raise ValueError(f"Invalid hex byte string: {text!r}") from exc


def parse_proxy_log(path: str, direction: str = "both") -> Tuple[List[ByteChunk], int]:
    if direction not in ("rx", "tx", "both"):
        raise ValueError(f"Invalid direction {direction!r}; expected rx, tx, or both")
    chunks: List[ByteChunk] = []
    skipped_text = 0
    pending_header: Optional[Tuple[float, str]] = None
    prev_raw_ms: Optional[float] = None
    day_offset_ms = 0.0

    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        for line in fh:
            hdr = HEADER_RE.match(line)
            if hdr:
                raw_ms = _hms_ms(hdr.group(1), hdr.group(2), hdr.group(3), hdr.group(4))
                if prev_raw_ms is not None and raw_ms < prev_raw_ms:
                    day_offset_ms += 86400.0 * 1000.0
                prev_raw_ms = raw_ms
                entry_dir = hdr.group(5)
                meta = hdr.group(6)
                if "TEXT" in meta:
                    skipped_text += 1
                    pending_header = None
                else:
                    pending_header = (raw_ms + day_offset_ms, entry_dir)
                continue

            if pending_header is not None:
                hx = HEX_LINE_RE.match(line)
                if hx:
                    ts_ms, entry_dir = pending_header
                    pending_header = None
                    if direction == "both" or direction.upper() == entry_dir:
                        chunks.append(ByteChunk(ts_ms, entry_dir, parse_hex_bytes(hx.group(1))))
    return chunks, skipped_text


def _ubx_checksum(body: bytes) -> bytes:
    ck_a = 0
    ck_b = 0
    for b in body:
        ck_a = (ck_a + b) & 0xFF
        ck_b = (ck_b + ck_a) & 0xFF
    return bytes((ck_a, ck_b))


def synth_ubx_nav_pvt(
    count: int = 1,
    fix_type: int = 3,
    sats: int = 6,
    lat_e7: int = 100572502,
    lon_e7: int = 766208101,
    hmsl_mm: int = 50000,
    itow_start_ms: int = 1000,
    itow_step_ms: int = 200,
) -> bytes:
    if count < 1:
        raise ValueError("count must be >= 1")
    out = bytearray()
    for idx in range(count):
        payload = bytearray(92)
        struct.pack_into("<I", payload, 0, (itow_start_ms + idx * itow_step_ms) & 0xFFFFFFFF)
        payload[20] = fix_type & 0xFF
        payload[21] = 0x01 if fix_type >= 2 else 0x00  # flags.gnssFixOK
        payload[23] = sats & 0xFF
        struct.pack_into("<iii", payload, 24, lon_e7, lat_e7, hmsl_mm)
        body = bytes((0x01, 0x07, 92, 0)) + bytes(payload)
        out.extend(b"\xB5\x62" + body + _ubx_checksum(body))
    return bytes(out)


def synth_crsf_channels(channels: Optional[Sequence[int]] = None, count: int = 1) -> bytes:
    if count < 1:
        raise ValueError("count must be >= 1")
    vals = tuple(channels) if channels is not None else (992,) * 16
    if len(vals) != 16:
        raise ValueError(f"Expected 16 CRSF channels, got {len(vals)}")
    packed = bytearray(22)
    bit_pos = 0
    for ch in vals:
        v = int(ch) & 0x07FF
        for _ in range(11):
            if v & 1:
                packed[bit_pos >> 3] |= 1 << (bit_pos & 7)
            v >>= 1
            bit_pos += 1
    body = bytes((0x16,)) + bytes(packed)
    frame = bytes((0xC8, len(body) + 1)) + body + bytes((com_proxy.crc8_dvb_s2(body),))
    return frame * count


def synth_msp1(cmd: int = 1, direction: str = ">", payload: bytes = b"", count: int = 1) -> bytes:
    if count < 1:
        raise ValueError("count must be >= 1")
    if direction not in ("<", ">", "!"):
        raise ValueError(f"Invalid MSP direction {direction!r}; expected <, >, or !")
    if len(payload) > 254:
        raise ValueError("MSPv1 payload must be <= 254 bytes")
    body = bytes((len(payload), cmd & 0xFF)) + payload
    frame = bytes((0x24, 0x4D, ord(direction))) + body + bytes((com_proxy.crc8_xor(body),))
    return frame * count


def _mavlink_crc_accumulate(byte_val: int, crc: int) -> int:
    tmp = byte_val ^ (crc & 0xFF)
    tmp = (tmp ^ (tmp << 4)) & 0xFF
    return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF


def synth_mavlink2_heartbeat(
    count: int = 1,
    sysid: int = 1,
    compid: int = 1,
    mav_type: int = 2,
    autopilot: int = 12,
    base_mode: int = 0x81,
    system_status: int = 3,
) -> bytes:
    if count < 1:
        raise ValueError("count must be >= 1")
    payload = struct.pack("<IBBBBB", 0, mav_type, autopilot, base_mode, system_status, 3)
    out = bytearray()
    for seq in range(count):
        header = bytes((len(payload), 0, 0, seq & 0xFF, sysid & 0xFF, compid & 0xFF, 0, 0, 0))
        crc = 0xFFFF
        for b in header + payload + bytes((50,)):  # MAVLINK_MSG_ID_HEARTBEAT_CRC == 50
            crc = _mavlink_crc_accumulate(b, crc)
        out.extend(bytes((0xFD,)) + header + payload + struct.pack("<H", crc))
    return bytes(out)


def inject_faults(
    data: bytes,
    seed: int = 0,
    noise_prefix: int = 0,
    bitflip: int = 0,
    drop: int = 0,
    truncate: int = 0,
) -> bytes:
    if noise_prefix < 0 or bitflip < 0 or drop < 0 or truncate < 0:
        raise ValueError("Fault counts must be >= 0")
    rng = random.Random(seed)
    buf = bytearray(data)

    if truncate:
        if truncate > len(buf):
            raise ValueError(f"truncate={truncate} exceeds payload length {len(buf)}")
        del buf[len(buf) - truncate :]

    if bitflip:
        total_bits = len(buf) * 8
        if bitflip > total_bits:
            raise ValueError(f"bitflip={bitflip} exceeds total bits {total_bits}")
        for pos in rng.sample(range(total_bits), bitflip):
            buf[pos >> 3] ^= 1 << (pos & 7)

    if drop:
        if drop > len(buf):
            raise ValueError(f"drop={drop} exceeds payload length {len(buf)}")
        for idx in sorted(rng.sample(range(len(buf)), drop), reverse=True):
            del buf[idx]

    if noise_prefix:
        prefix = bytes(rng.getrandbits(8) for _ in range(noise_prefix))
        buf = bytearray(prefix) + buf

    return bytes(buf)


def rechunk(
    chunks: Sequence[ByteChunk],
    chunk_size: int = 0,
    fuzz_splits: bool = False,
    seed: int = 0,
    gap_ms: Optional[float] = None,
) -> List[ByteChunk]:
    if chunk_size < 0:
        raise ValueError("chunk_size must be >= 0")
    if gap_ms is not None and gap_ms < 0:
        raise ValueError("gap_ms must be >= 0")
    rng = random.Random(seed)
    out: List[ByteChunk] = []

    if chunk_size == 0 and not fuzz_splits:
        t_ms = 0.0
        for idx, ch in enumerate(chunks):
            ts = (0.0 if idx == 0 else t_ms + gap_ms) if gap_ms is not None else ch.time_ms
            out.append(ByteChunk(ts, ch.direction, ch.data))
            t_ms = ts
        return out

    # Flatten contiguous same-direction runs so chunk splits cross original boundaries.
    runs: List[Tuple[float, str, bytes]] = []
    for ch in chunks:
        if runs and runs[-1][1] == ch.direction:
            runs[-1] = (runs[-1][0], ch.direction, runs[-1][2] + ch.data)
        else:
            runs.append((ch.time_ms, ch.direction, ch.data))

    t_ms = 0.0
    first = True
    for base_ts, entry_dir, blob in runs:
        pos = 0
        while pos < len(blob):
            if fuzz_splits:
                step = rng.randint(1, max(1, min(64, len(blob) - pos)))
            else:
                step = chunk_size
            piece = blob[pos : pos + step]
            pos += step
            if gap_ms is not None:
                ts = 0.0 if first else t_ms + gap_ms
            else:
                ts = base_ts if first else max(t_ms, base_ts)
            first = False
            t_ms = ts
            out.append(ByteChunk(ts, entry_dir, piece))
    return out


def feed_proxy(chunks: Sequence[ByteChunk]) -> dict:
    inspector = com_proxy.StreamFrameTracker()
    streams = {"TX": com_proxy.ProtocolFrameStream(), "RX": com_proxy.ProtocolFrameStream()}
    event_counts: Counter = Counter()
    stream_protocols: Counter = Counter()
    bad_crc = 0
    clock_s = [0.0]

    orig_monotonic = com_proxy.time.monotonic
    com_proxy.time.monotonic = lambda: clock_s[0]
    try:
        base_ms = chunks[0].time_ms if chunks else 0.0
        for ch in chunks:
            clock_s[0] = max(clock_s[0], (ch.time_ms - base_ms) / 1000.0)
            for ev in inspector.feed(ch.direction, ch.data, now_mono=clock_s[0]):
                event_counts[ev.kind] += 1
                if ev.kind == "BAD_CRC":
                    bad_crc += 1
            for proto, _frame in streams[ch.direction].feed(ch.data):
                stream_protocols[proto] += 1
    finally:
        com_proxy.time.monotonic = orig_monotonic

    return {
        "chunks": len(chunks),
        "bytes": sum(len(c.data) for c in chunks),
        "bad_crc": bad_crc,
        "events": dict(sorted(event_counts.items())),
        "stream_protocols": dict(sorted(stream_protocols.items())),
    }


def format_c_array(data: bytes, name: str = "fake_bytes", width: int = 12) -> str:
    lines = [f"static const uint8_t {name}[{len(data)}] = {{"]
    for i in range(0, len(data), width):
        chunk = ", ".join(f"0x{b:02X}" for b in data[i : i + width])
        lines.append(f"    {chunk},")
    lines.append("};")
    return "\n".join(lines)


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Replay proxy logs or inject synthetic/mutated device bytes.")
    src = p.add_mutually_exclusive_group(required=True)
    src.add_argument("--log", help="Path to com_proxy.py log file")
    src.add_argument("--bin", help="Path to raw binary capture file")
    src.add_argument("--hex", help="Inline hex byte string")
    src.add_argument("--synth", choices=("ubx", "crsf", "msp", "mavlink2"), help="Generate synthetic frames")

    p.add_argument("--direction", choices=("rx", "tx", "both"), default="rx")
    p.add_argument("--count", type=int, default=1, help="Synthetic frame count")
    p.add_argument("--fix", type=int, default=3, help="UBX fixType (default: 3)")
    p.add_argument("--sats", type=int, default=6, help="UBX numSV (default: 6)")
    p.add_argument("--lat", type=int, default=100572502, help="UBX lat in 1e-7 deg")
    p.add_argument("--lon", type=int, default=766208101, help="UBX lon in 1e-7 deg")
    p.add_argument("--channels", help="Comma-separated 16 CRSF 11-bit channel values")
    p.add_argument("--msp-cmd", type=int, default=1)
    p.add_argument("--msp-dir", choices=("<", ">", "!"), default=">")
    p.add_argument("--msp-payload", default="", help="MSPv1 payload hex bytes")

    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--noise-prefix", type=int, default=0)
    p.add_argument("--bitflip", type=int, default=0)
    p.add_argument("--drop", type=int, default=0)
    p.add_argument("--truncate", type=int, default=0)
    p.add_argument("--chunk", type=int, default=0, help="Fixed chunk size (0 keeps original)")
    p.add_argument("--fuzz-splits", action="store_true", help="Split into deterministic random chunk sizes")
    p.add_argument("--gap-ms", type=float, default=None, help="Override inter-chunk gap in milliseconds")

    p.add_argument("--target", choices=("proxy", "hex", "raw", "c-array"), default="proxy")
    p.add_argument("--json", action="store_true", help="Emit JSON summary for --target proxy")
    return p


def _load_source_chunks(args: argparse.Namespace) -> Tuple[List[ByteChunk], int]:
    if args.log:
        return parse_proxy_log(args.log, direction=args.direction)
    entry_dir = "TX" if args.direction == "tx" else "RX"
    if args.bin:
        with open(args.bin, "rb") as fh:
            return [ByteChunk(0.0, entry_dir, fh.read())], 0
    if args.hex:
        return [ByteChunk(0.0, entry_dir, parse_hex_bytes(args.hex))], 0
    if args.synth == "ubx":
        blob = synth_ubx_nav_pvt(count=args.count, fix_type=args.fix, sats=args.sats, lat_e7=args.lat, lon_e7=args.lon)
    elif args.synth == "crsf":
        vals = [int(x.strip()) for x in args.channels.split(",")] if args.channels else None
        blob = synth_crsf_channels(channels=vals, count=args.count)
    elif args.synth == "msp":
        blob = synth_msp1(cmd=args.msp_cmd, direction=args.msp_dir, payload=parse_hex_bytes(args.msp_payload), count=args.count)
    else:
        blob = synth_mavlink2_heartbeat(count=args.count)
    return [ByteChunk(0.0, entry_dir, blob)], 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _build_parser().parse_args(argv)
    try:
        chunks, skipped_text = _load_source_chunks(args)
        if any((args.noise_prefix, args.bitflip, args.drop, args.truncate)):
            merged = b"".join(c.data for c in chunks)
            mut_dir = chunks[0].direction if chunks else "RX"
            mutated = inject_faults(
                merged,
                seed=args.seed,
                noise_prefix=args.noise_prefix,
                bitflip=args.bitflip,
                drop=args.drop,
                truncate=args.truncate,
            )
            chunks = [ByteChunk(0.0, mut_dir, mutated)]
        chunks = rechunk(chunks, chunk_size=args.chunk, fuzz_splits=args.fuzz_splits, seed=args.seed, gap_ms=args.gap_ms)
    except (OSError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    if args.target == "raw":
        sys.stdout.buffer.write(b"".join(c.data for c in chunks))
        sys.stdout.buffer.flush()
        return 0
    if args.target == "hex":
        for ch in chunks:
            print(ch.data.hex(" ").upper())
        return 0
    if args.target == "c-array":
        print(format_c_array(b"".join(c.data for c in chunks)))
        return 0

    report = feed_proxy(chunks)
    report["skipped_text_blocks"] = skipped_text
    if args.json:
        print(json.dumps(report, sort_keys=True))
    else:
        print(
            f"chunks={report['chunks']} bytes={report['bytes']} "
            f"bad_crc={report['bad_crc']} skipped_text={skipped_text} "
            f"stream={report['stream_protocols']} events={report['events']}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
