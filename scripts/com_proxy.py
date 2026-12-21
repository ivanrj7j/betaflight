#!/usr/bin/env python3
"""
Serial Monitor, Host-Offloaded Debugger & Dual-Mode (WS & TCP) Betaflight Proxy.

Features:
  - Creates a dedicated per-session folder on every run by default
    (e.g., scripts/proxy_logs/com6_20261205_152000/com6_proxy.log).
  - Stateful TX/RX stream reassembly across arbitrary USB chunk boundaries:
      * MSPv1 ($M) XOR checksum validation & MSPv2 ($X) CRC8_DVB_S2 (0xD5) validation
      * Named MSP command & $M! / $X! firmware rejection alerts
      * Stray 0x02 CLI-entry byte detection during binary MSP traffic
      * >2.2s quiet / >8.5s retry stall watchdog with 64-frame host ring auto-dump
      * Decoders for MSP_DEBUG (cmd=254), [HBHEX ...], [T2FRZ ...], and RISC-V mcause traps
      * MAVLink v1 (0xFE) & v2 (0xFD) frame tagging for TARANG telemetry bringup
  - Keeps listening for Betaflight Configurator (ws://127.0.0.1:5761 or tcp://127.0.0.1:5761)
    across serial disconnects and supports live port/baud switching (:ports, :port, :baud).
"""

import argparse
import base64
from collections import deque
from dataclasses import dataclass
import hashlib
import os
from queue import Empty, Full, Queue
import re
import select
import socket
import struct
import sys
import threading
import time

try:
    import serial
    from serial import SerialException
    from serial.tools import list_ports
except ImportError:
    serial = None
    SerialException = OSError
    list_ports = None

try:
    import msvcrt
except ImportError:
    msvcrt = None


WS_MAGIC_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
DEFAULT_SERIAL_PORT = "COM9"
DEFAULT_BAUD = 115200
DEFAULT_LISTEN_HOST = "127.0.0.1"
DEFAULT_LISTEN_PORT = 5761
CRC8_DVB_S2_POLY = 0xD5

MSP_CMD_NAMES = {
    1: "MSP_API_VERSION",
    2: "MSP_FC_VARIANT",
    3: "MSP_FC_VERSION",
    4: "MSP_BOARD_INFO",
    5: "MSP_BUILD_INFO",
    36: "MSP_FEATURE_CONFIG",
    42: "MSP_MIXER_CONFIG",
    68: "MSP_REBOOT",
    70: "MSP_DATAFLASH_SUMMARY",
    79: "MSP_SDCARD_SUMMARY",
    80: "MSP_BLACKBOX_CONFIG",
    90: "MSP_ADVANCED_CONFIG",
    99: "MSP_SET_ARMING_DISABLED",
    101: "MSP_STATUS",
    102: "MSP_RAW_IMU",
    104: "MSP_MOTOR",
    108: "MSP_ATTITUDE",
    110: "MSP_ANALOG",
    116: "MSP_BOXNAMES",
    118: "MSP_WP",
    130: "MSP_BATTERY_STATE",
    131: "MSP_MOTOR_CONFIG",
    150: "MSP_STATUS_EX",
    160: "MSP_UID",
    200: "MSP_SET_RAW_RC",
    209: "MSP_SET_WP",
    214: "MSP_SET_MOTOR",
    240: "MSP_ACC_TRIM",
    246: "MSP_SET_RTC",
    254: "MSP_DEBUG",
    0x1009: "MSP2_COMMON_SERIAL_CONFIG",
    0x3001: "MSP2_MOTOR_OUTPUT_REORDERING",
    0x3006: "MSP2_GET_TEXT",
    0x300C: "MSP2_MCU_INFO",
}

MAVLINK_MSG_NAMES = {
    0: "HEARTBEAT",
    1: "SYS_STATUS",
    20: "PARAM_REQUEST_READ",
    21: "PARAM_REQUEST_LIST",
    22: "PARAM_VALUE",
    24: "GPS_RAW_INT",
    30: "ATTITUDE",
    33: "GLOBAL_POSITION_INT",
    39: "MISSION_ITEM",
    40: "MISSION_REQUEST",
    42: "MISSION_CURRENT",
    43: "MISSION_REQUEST_LIST",
    44: "MISSION_COUNT",
    47: "MISSION_ACK",
    51: "MISSION_REQUEST_INT",
    73: "MISSION_ITEM_INT",
    76: "COMMAND_LONG",
    77: "COMMAND_ACK",
    251: "NAMED_VALUE_FLOAT",
    252: "NAMED_VALUE_INT",
    253: "STATUSTEXT",
}

RISCV_MCAUSE_NAMES = {
    0: "Instruction Address Misaligned",
    1: "Instruction Access Fault",
    2: "Illegal Instruction (RVC/unsupported opcode)",
    3: "Breakpoint",
    4: "Load Address Misaligned",
    5: "Load Access Fault (unmapped/non-XIP)",
    6: "Store/AMO Address Misaligned",
    7: "Store/AMO Access Fault (unmapped/non-XIP)",
    11: "Machine ECALL",
}


def now_ts():
    """Return local wall-clock timestamp with millisecond precision."""
    t = time.time()
    lt = time.localtime(t)
    ms = int((t - int(t)) * 1000)
    return time.strftime("%H:%M:%S", lt) + f".{ms:03d}"


def run_stamp(epoch_sec=None):
    """Return filename-safe YYYYMMDD_HHMMSS timestamp for the current run."""
    lt = time.localtime(epoch_sec if epoch_sec is not None else time.time())
    return time.strftime("%Y%m%d_%H%M%S", lt)


def normalize_serial_port(port_name):
    """Normalize shorthand port names like com9 (Windows) or usb0 (Linux)."""
    port = (port_name or "").strip()
    if not port:
        return ""
    m = re.fullmatch(r"com(\d+)", port, re.IGNORECASE)
    if m:
        return f"COM{m.group(1)}"
    m = re.fullmatch(r"(?:tty)?usb(\d+)", port, re.IGNORECASE)
    if m:
        return f"/dev/ttyUSB{m.group(1)}"
    m = re.fullmatch(r"(?:tty)?acm(\d+)", port, re.IGNORECASE)
    if m:
        return f"/dev/ttyACM{m.group(1)}"
    m = re.fullmatch(r"ttys(\d+)", port, re.IGNORECASE)
    if m:
        return f"/dev/ttyS{m.group(1)}"
    return port


def sanitize_port_for_filename(port_name):
    """Normalize a serial port string into a safe lowercase filename prefix."""
    base = os.path.basename(port_name.strip()) if port_name else "serial"
    cleaned = re.sub(r"[^A-Za-z0-9_-]+", "_", base).strip("_").lower()
    return cleaned or "serial"


def make_default_session_dir(port_name, log_root=None, epoch_sec=None):
    """Build a unique per-run folder path under proxy_logs/."""
    root = log_root or os.path.join(os.path.dirname(os.path.abspath(__file__)), "proxy_logs")
    prefix = sanitize_port_for_filename(port_name)
    return os.path.join(os.path.abspath(root), f"{prefix}_{run_stamp(epoch_sec)}")


def prepare_output_files(
    port_name,
    out_path=None,
    log_root=None,
    enable_raw=False,
    raw_out=None,
    epoch_sec=None,
):
    """Create session folder on disk and return (log_path, raw_path, session_dir)."""
    prefix = sanitize_port_for_filename(port_name)
    if out_path:
        log_path = os.path.abspath(out_path)
        session_dir = os.path.dirname(log_path)
    else:
        session_dir = make_default_session_dir(port_name, log_root=log_root, epoch_sec=epoch_sec)
        log_path = os.path.join(session_dir, f"{prefix}_proxy.log")

    if session_dir:
        os.makedirs(session_dir, exist_ok=True)

    raw_path = None
    if raw_out:
        raw_path = os.path.abspath(raw_out)
        raw_dir = os.path.dirname(raw_path)
        if raw_dir:
            os.makedirs(raw_dir, exist_ok=True)
    elif enable_raw:
        raw_path = os.path.join(session_dir, "raw_rx.bin")

    return log_path, raw_path, session_dir


def format_saved_logs_summary(log_paths):
    """Format a shutdown summary listing saved log file names and full paths."""
    paths = [p for p in log_paths if p]
    if not paths:
        return ""
    lines = ["Saved log file(s):"]
    for p in paths:
        abs_p = os.path.abspath(p)
        lines.append(f"  - {os.path.basename(abs_p)} ({abs_p})")
    return "\n".join(lines)


def enumerate_serial_ports():
    """Return list of (device, description) for currently attached serial ports."""
    if list_ports is None:
        return []
    try:
        return [(p.device, p.description or "") for p in sorted(list_ports.comports(), key=lambda x: x.device)]
    except Exception:
        return []


def format_available_ports():
    """Format attached COM/tty serial ports for human-readable status messages."""
    ports = enumerate_serial_ports()
    if not ports:
        return "none detected"
    return ", ".join(f"{dev} ({desc})" if desc else dev for dev, desc in ports)


def crc8_xor(data):
    """Compute MSPv1 XOR checksum."""
    chk = 0
    for b in data:
        chk ^= b
    return chk & 0xFF


def crc8_dvb_s2(data, init=0):
    """Compute MSPv2 CRC8_DVB_S2 checksum (polynomial 0xD5, matching crc.c)."""
    crc = init & 0xFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ CRC8_DVB_S2_POLY) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def msp_cmd_label(cmd):
    name = MSP_CMD_NAMES.get(cmd)
    return f"{cmd} ({name})" if name else str(cmd)


@dataclass
class FrameEvent:
    kind: str  # MSP_OK, MSP_REJECT, MSP_DEBUG, BAD_CRC, STRAY_CLI_0X02, HBHEX, T2FRZ, TRAP_PANIC, MAVLINK
    direction: str
    summary: str
    cmd: int = -1
    alert: bool = False


class StreamFrameTracker:
    """Stateful TX/RX protocol reassembler, CRC verifier, telemetry decoder, and stall detector."""

    def __init__(self, stall_quiet_sec=2.2, stall_hard_sec=8.5, ring_len=64):
        self.stall_quiet_sec = float(stall_quiet_sec)
        self.stall_hard_sec = float(stall_hard_sec)
        self.history = deque(maxlen=ring_len)
        self._buf = {"TX": bytearray(), "RX": bytearray()}
        self._line_buf = bytearray()
        self._lock = threading.Lock()
        self.reset_stats()

    def reset_stats(self):
        with self._lock:
            self.tx_packets = 0
            self.rx_packets = 0
            self.tx_bad_crc = 0
            self.rx_bad_crc = 0
            self.msp_rejects = 0
            self.stray_cli_bytes = 0
            self.last_tx_mono = None
            self.last_rx_mono = None
            self.last_tx_after_rx_mono = None
            self.max_rx_gap_sec = 0.0
            self.stall_dumped = False
            self.seen_msp_rx = False
            self.last_debug_vals = None
            self.history.clear()
            self._buf["TX"].clear()
            self._buf["RX"].clear()
            self._line_buf.clear()

    def _record_history(self, direction, summary):
        self.history.append(f"[{now_ts()}] [{direction}] {summary}")

    def _decode_ascii_line(self, line_text):
        line = line_text.strip()
        if not line:
            return None

        if line.startswith("[INA219 config[0x00]=") and line.endswith("]"):
            self._record_history("RX", line)
            return FrameEvent("INA219", "RX", line, alert=False)

        if line.startswith("[HBHEX ") and line.endswith("]"):
            fields = [x.strip() for x in line[7:-1].split(",")]
            if len(fields) >= 9:
                summary = (
                    f"[DECODED HBHEX] ms={fields[0]} maxLoopUs={fields[1]} "
                    f"minSp=0x{fields[2]} u1Err={fields[3]} u2Err={fields[4]} "
                    f"i2c0Err={fields[5]} i2c2Err={fields[6]} spi3={fields[7]} ok={fields[8]}"
                )
            else:
                summary = f"[DECODED HBHEX] raw={line}"
            self._record_history("RX", summary)
            return FrameEvent("HBHEX", "RX", summary, alert=False)

        if line.startswith("[T2FRZ"):
            summary = f"[DEADMAN FREEZE] {line}"
            self._record_history("RX", summary)
            return FrameEvent("T2FRZ", "RX", summary, alert=True)

        m_cause = re.search(r"mcause=0x([0-9a-fA-F]+)", line)
        if m_cause or "[FATAL TRAP PANIC]" in line:
            desc = ""
            if m_cause:
                code = int(m_cause.group(1), 16)
                is_irq = (code & 0x80000000) != 0
                base_code = code & 0x7FFFFFFF
                cause_txt = f"IRQ #{base_code}" if is_irq else RISCV_MCAUSE_NAMES.get(base_code, f"Trap {base_code}")
                desc = f" -> {cause_txt}"
            summary = f"[TRAP DECODED] {line}{desc}"
            self._record_history("RX", summary)
            return FrameEvent("TRAP_PANIC", "RX", summary, alert=True)

        return None

    def _flush_line_byte(self, b, events):
        if b == 0x0A:
            text = self._line_buf.decode("utf-8", errors="replace")
            self._line_buf.clear()
            ev = self._decode_ascii_line(text)
            if ev is not None:
                events.append(ev)
        elif b == 0x0D:
            return
        elif 0x20 <= b <= 0x7E:
            if len(self._line_buf) < 256:
                self._line_buf.append(b)
        else:
            self._line_buf.clear()

    def _handle_valid_msp(self, direction, proto, dchar, cmd, payload, now_mono, events):
        label = msp_cmd_label(cmd)
        summary = f"{proto}({dchar} cmd={label} len={len(payload)})"
        self._record_history(direction, summary)

        if direction == "TX":
            self.tx_packets += 1
            self.last_tx_mono = now_mono
            if self.last_rx_mono is None or now_mono >= self.last_rx_mono:
                if self.last_tx_after_rx_mono is None:
                    self.last_tx_after_rx_mono = now_mono
        else:
            self.rx_packets += 1
            self.seen_msp_rx = True
            if self.last_rx_mono is not None:
                gap = now_mono - self.last_rx_mono
                if gap > self.max_rx_gap_sec:
                    self.max_rx_gap_sec = gap
            self.last_rx_mono = now_mono
            self.last_tx_after_rx_mono = None
            self.stall_dumped = False

        if dchar == "!":
            self.msp_rejects += 1
            rej_summary = f"[MSP REJECT] {summary}"
            events.append(FrameEvent("MSP_REJECT", direction, rej_summary, cmd=cmd, alert=True))
            return

        events.append(FrameEvent("MSP_OK", direction, summary, cmd=cmd, alert=False))
        if direction == "RX" and dchar == ">" and cmd == 254 and len(payload) == 16:
            vals = struct.unpack("<8h", payload)
            self.last_debug_vals = vals
            dbg_txt = " ".join(f"d{idx}={v}" for idx, v in enumerate(vals))
            dbg_summary = f"[MSP_DEBUG] {dbg_txt}"
            self._record_history("RX", dbg_summary)
            events.append(FrameEvent("MSP_DEBUG", "RX", dbg_summary, cmd=254, alert=False))

    def feed(self, direction, data, now_mono=None):
        """Incrementally parse TX or RX bytes and return list of FrameEvent objects."""
        if not data:
            return []
        if now_mono is None:
            now_mono = time.monotonic()
        direction = "TX" if direction.startswith("TX") else "RX"
        events = []

        with self._lock:
            buf = self._buf[direction]
            buf.extend(data)
            i = 0
            n = len(buf)
            while i < n:
                # 1. MSPv1 ($M<, $M>, $M!)
                if buf[i] == 0x24 and i + 1 < n and buf[i + 1] == 0x4D:
                    if i + 2 >= n:
                        break
                    if buf[i + 2] in (0x3C, 0x3E, 0x21):
                        if i + 6 > n:
                            break
                        sz = buf[i + 3]
                        cmd = buf[i + 4]
                        total = 6 + sz
                        if i + total > n:
                            break
                        expected_crc = crc8_xor(buf[i + 3 : i + 5 + sz])
                        actual_crc = buf[i + 5 + sz]
                        if expected_crc == actual_crc:
                            payload = bytes(buf[i + 5 : i + 5 + sz])
                            self._handle_valid_msp(
                                direction, "MSP1", chr(buf[i + 2]), cmd, payload, now_mono, events
                            )
                            self._line_buf.clear()
                            i += total
                            continue
                        if direction == "TX":
                            self.tx_bad_crc += 1
                        else:
                            self.rx_bad_crc += 1
                        msg = (
                            f"[BAD CRC MSP1] cmd={msp_cmd_label(cmd)} len={sz} "
                            f"got=0x{actual_crc:02X} exp=0x{expected_crc:02X}"
                        )
                        self._record_history(direction, msg)
                        events.append(FrameEvent("BAD_CRC", direction, msg, cmd=cmd, alert=True))
                        i += 1
                        continue

                # 2. MSPv2 ($X<, $X>, $X!)
                if buf[i] == 0x24 and i + 1 < n and buf[i + 1] == 0x58:
                    if i + 2 >= n:
                        break
                    if buf[i + 2] in (0x3C, 0x3E, 0x21):
                        if i + 9 > n:
                            break
                        cmd = buf[i + 4] | (buf[i + 5] << 8)
                        sz = buf[i + 6] | (buf[i + 7] << 8)
                        total = 9 + sz
                        if i + total > n:
                            break
                        expected_crc = crc8_dvb_s2(buf[i + 3 : i + 8 + sz])
                        actual_crc = buf[i + 8 + sz]
                        if expected_crc == actual_crc:
                            payload = bytes(buf[i + 8 : i + 8 + sz])
                            self._handle_valid_msp(
                                direction, "MSP2", chr(buf[i + 2]), cmd, payload, now_mono, events
                            )
                            self._line_buf.clear()
                            i += total
                            continue
                        if direction == "TX":
                            self.tx_bad_crc += 1
                        else:
                            self.rx_bad_crc += 1
                        msg = (
                            f"[BAD CRC MSP2] cmd={msp_cmd_label(cmd)} len={sz} "
                            f"got=0x{actual_crc:02X} exp=0x{expected_crc:02X}"
                        )
                        self._record_history(direction, msg)
                        events.append(FrameEvent("BAD_CRC", direction, msg, cmd=cmd, alert=True))
                        i += 1
                        continue

                # Wait for second header byte if '$' lands right at chunk end
                if buf[i] == 0x24 and i + 1 == n:
                    break

                # 3. MAVLink v1 (0xFE) / MAVLink v2 (0xFD)
                if buf[i] in (0xFE, 0xFD):
                    is_v2 = buf[i] == 0xFD
                    hdr_len = 10 if is_v2 else 6
                    if i + hdr_len > n:
                        break
                    pay_len = buf[i + 1]
                    total = hdr_len + pay_len + 2
                    if i + total > n:
                        break
                    msgid = (
                        (buf[i + 7] | (buf[i + 8] << 8) | (buf[i + 9] << 16))
                        if is_v2
                        else buf[i + 5]
                    )
                    mname = MAVLINK_MSG_NAMES.get(msgid, str(msgid))
                    ver = "MAV2" if is_v2 else "MAV1"
                    summary = f"{ver}(msgid={msgid} {mname} len={pay_len})"
                    self._record_history(direction, summary)
                    events.append(FrameEvent("MAVLINK", direction, summary, cmd=msgid, alert=False))
                    self._line_buf.clear()
                    i += total
                    continue

                # 4. Stray 0x02 CLI entry trap & ASCII diagnostic lines on RX
                b = buf[i]
                if direction == "RX":
                    if b == 0x02 and self.seen_msp_rx:
                        self.stray_cli_bytes += 1
                        msg = "[STRAY 0x02] Non-MSP 0x02 (CLI binary trigger) received during MSP session!"
                        self._record_history("RX", msg)
                        events.append(FrameEvent("STRAY_CLI_0X02", "RX", msg, alert=True))
                    else:
                        self._flush_line_byte(b, events)
                i += 1

            del buf[:i]
            # Bound unparsed residue against pathological noise
            if len(buf) > 4096:
                del buf[:-512]

        return events

    def check_stall(self, now_mono=None):
        """Return formatted stall dump if an unanswered TX exceeds quiet/hard thresholds."""
        if now_mono is None:
            now_mono = time.monotonic()
        with self._lock:
            if self.stall_dumped or self.last_tx_after_rx_mono is None or self.last_rx_mono is None:
                return None
            since_rx = now_mono - self.last_rx_mono
            since_tx = now_mono - (self.last_tx_mono or self.last_tx_after_rx_mono)
            stalled_quiet = (since_rx >= self.stall_quiet_sec) and (since_tx >= 1.2)
            stalled_hard = since_rx >= self.stall_hard_sec
            if not (stalled_quiet or stalled_hard):
                return None
            self.stall_dumped = True
            return self.format_ring_dump(
                header=(
                    f"[PROXY STALL] No FC reply for {since_rx:.2f}s "
                    f"(tx={self.tx_packets} rx={self.rx_packets} "
                    f"rxBadCrc={self.rx_bad_crc} rejects={self.msp_rejects})"
                )
            )

    def format_stats(self):
        with self._lock:
            dbg = f" | lastDebug={self.last_debug_vals}" if self.last_debug_vals is not None else ""
            return (
                f"[STATS] tx={self.tx_packets} rx={self.rx_packets} "
                f"txBadCrc={self.tx_bad_crc} rxBadCrc={self.rx_bad_crc} "
                f"rejects={self.msp_rejects} stray0x02={self.stray_cli_bytes} "
                f"maxRxGap={self.max_rx_gap_sec:.3f}s{dbg}"
            )

    def format_ring_dump(self, header=None):
        entries = list(self.history)
        lines = [header or f"[RING DUMP ({len(entries)}/{self.history.maxlen} frames)]"]
        if not entries:
            lines.append("  (empty)")
        else:
            lines.extend(f"  {item}" for item in entries)
        return "\n".join(lines)


def describe_msp_packets(data):
    """Return brief MSP v1/v2 frame tags found in a single chunk (compat helper)."""
    tags = []
    i = 0
    n = len(data)
    while i + 5 < n:
        if data[i] == 0x24 and data[i + 1] == 0x4D and data[i + 2] in (0x3C, 0x3E, 0x21):
            direction = chr(data[i + 2])
            size = data[i + 3]
            cmd = data[i + 4]
            tags.append(f"MSP1({direction} cmd={cmd} len={size})")
            i += max(6 + size, 1)
            continue
        if data[i] == 0x24 and data[i + 1] == 0x58 and data[i + 2] in (0x3C, 0x3E, 0x21) and i + 8 < n:
            direction = chr(data[i + 2])
            cmd = data[i + 4] | (data[i + 5] << 8)
            size = data[i + 6] | (data[i + 7] << 8)
            tags.append(f"MSP2({direction} cmd={cmd} len={size})")
            i += max(9 + size, 1)
            continue
        i += 1
    return " ".join(tags)


def format_ascii_preview(data):
    """Render printable ASCII and escaped control chars cleanly."""
    out = []
    for b in data:
        if b == 0x0D:
            out.append("\\r")
        elif b == 0x0A:
            out.append("\\n")
        elif b == 0x09:
            out.append("\\t")
        elif 0x20 <= b <= 0x7E:
            out.append(chr(b))
        else:
            out.append(f"\\x{b:02X}")
    return "".join(out)


def is_mostly_printable_text(data):
    """Heuristic: true when chunk is boot/CLI ASCII text with no MSP binary framing."""
    if not data:
        return False
    if b"$M<" in data or b"$M>" in data or b"$M!" in data or b"$X<" in data or b"$X>" in data or b"$X!" in data:
        return False
    for b in data:
        if b in (0x09, 0x0A, 0x0D):
            continue
        if 0x20 <= b <= 0x7E:
            continue
        return False
    return True


def build_ws_frame(opcode, payload):
    """Encode an unmasked server-to-client RFC 6455 WebSocket frame."""
    header = bytearray([0x80 | (opcode & 0x0F)])
    length = len(payload)
    if length < 126:
        header.append(length)
    elif length <= 0xFFFF:
        header.append(126)
        header.extend(struct.pack("!H", length))
    else:
        header.append(127)
        header.extend(struct.pack("!Q", length))
    return bytes(header) + payload


def recv_exact(sock, count):
    """Read exact byte count from sock or return None on EOF."""
    buf = bytearray()
    while len(buf) < count:
        chunk = sock.recv(count - len(buf))
        if not chunk:
            return None
        buf.extend(chunk)
    return bytes(buf)


def read_ws_frame(sock):
    """Decode a single RFC 6455 WebSocket frame; returns (opcode, payload) or (None, None)."""
    head = recv_exact(sock, 2)
    if head is None:
        return None, None
    b0, b1 = head[0], head[1]
    opcode = b0 & 0x0F
    masked = (b1 & 0x80) != 0
    length = b1 & 0x7F
    if length == 126:
        ext = recv_exact(sock, 2)
        if ext is None:
            return None, None
        length = struct.unpack("!H", ext)[0]
    elif length == 127:
        ext = recv_exact(sock, 8)
        if ext is None:
            return None, None
        length = struct.unpack("!Q", ext)[0]
    mask_key = b""
    if masked:
        mask_key = recv_exact(sock, 4)
        if mask_key is None:
            return None, None
    payload = recv_exact(sock, length) if length > 0 else b""
    if payload is None:
        return None, None
    if masked and length > 0:
        unmasked = bytearray(length)
        for idx in range(length):
            unmasked[idx] = payload[idx] ^ mask_key[idx & 3]
        payload = bytes(unmasked)
    return opcode, payload


def try_ws_handshake(sock, request_bytes):
    """Validate HTTP WebSocket upgrade headers and send 101 Switching Protocols."""
    text = request_bytes.decode("latin1", errors="replace")
    lines = text.split("\r\n")
    headers = {}
    for line in lines[1:]:
        if ":" in line:
            k, v = line.split(":", 1)
            headers[k.strip().lower()] = v.strip()

    key = headers.get("sec-websocket-key")
    upgrade = headers.get("upgrade", "").lower()
    if not key or "websocket" not in upgrade:
        sock.sendall(
            b"HTTP/1.1 400 Bad Request\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\n"
            b"Expected WebSocket upgrade or raw TCP Betaflight MSP stream.\r\n"
        )
        return False, "invalid-upgrade"

    accept_raw = (key + WS_MAGIC_GUID).encode("ascii")
    accept_b64 = base64.b64encode(hashlib.sha1(accept_raw).digest()).decode("ascii")

    proto_line = ""
    chosen_proto = None
    req_protos = headers.get("sec-websocket-protocol", "")
    if req_protos:
        tokens = [p.strip() for p in req_protos.split(",") if p.strip()]
        if "binary" in tokens:
            chosen_proto = "binary"
        elif tokens:
            chosen_proto = tokens[0]
        if chosen_proto:
            proto_line = f"Sec-WebSocket-Protocol: {chosen_proto}\r\n"

    resp = (
        "HTTP/1.1 101 Switching Protocols\r\n"
        "Upgrade: websocket\r\n"
        "Connection: Upgrade\r\n"
        f"Sec-WebSocket-Accept: {accept_b64}\r\n"
        f"{proto_line}"
        "\r\n"
    ).encode("ascii")
    sock.sendall(resp)
    origin = headers.get("origin", "-")
    return True, f"origin={origin} proto={chosen_proto or '-'}"


def read_http_header_block(sock, stop_event=None):
    """Wait for client's first byte and distinguish HTTP WebSocket Upgrade from raw TCP."""
    while True:
        if stop_event is not None and stop_event.is_set():
            return "eof", b""
        ready, _, _ = select.select([sock], [], [], 0.2)
        if ready:
            break

    peeked = sock.recv(16, socket.MSG_PEEK)
    if not peeked:
        return "eof", b""

    upper = peeked.upper()
    if upper.startswith((b"GET ", b"HEAD ", b"POST ", b"OPTIONS ")):
        buf = bytearray()
        sock.settimeout(2.0)
        while b"\r\n\r\n" not in buf and len(buf) < 16384:
            chunk = sock.recv(1024)
            if not chunk:
                return "eof", bytes(buf)
            buf.extend(chunk)
        sock.settimeout(None)
        return "ws", bytes(buf)

    return "tcp", b""


def default_serial_opener(port, baud):
    """Open physical serial port via pyserial with short timeout for clean switching."""
    if serial is None:
        raise RuntimeError("pyserial is not installed")
    return serial.Serial(port, baud, timeout=0.05, write_timeout=1.0)


class ProtocolFrameStream:
    """Separate complete MSP and MAVLink frames on one byte stream."""

    def __init__(self):
        self.pending = bytearray()
        self.last_read = None

    def fragment_expired(self, now):
        return bool(self.pending) and self.last_read is not None and now - self.last_read >= 0.1

    def feed(self, data, now=None):
        if now is None:
            now = time.monotonic()
        if self.fragment_expired(now):
            self.pending.clear()
        self.last_read = now
        self.pending.extend(data)
        result = []
        offset = 0
        while offset < len(self.pending):
            frame_size, protocol = self.frame_header(offset)
            if frame_size is None or len(self.pending) - offset < frame_size:
                break
            if not frame_size:
                offset += 1
                continue
            frame = bytes(self.pending[offset:offset + frame_size])
            if protocol == "msp":
                checksum = crc8_xor if frame[1] == ord("M") else crc8_dvb_s2
                if checksum(frame[3:-1]) != frame[-1]:
                    offset += frame_size
                    continue
            result.append((protocol, frame))
            offset += frame_size
        del self.pending[:offset]
        return result

    def frame_header(self, offset):
        magic = self.pending[offset]
        if magic not in (ord("$"), 0xFE, 0xFD):
            return 0, None
        available = len(self.pending) - offset
        if magic == 0xFE:
            return (8 + self.pending[offset + 1] if available >= 2 else None), "mavlink"
        if magic == 0xFD:
            if available < 3:
                return None, "mavlink"
            flags = self.pending[offset + 2]
            if flags & ~1:
                return 0, None
            return 12 + self.pending[offset + 1] + (13 if flags & 1 else 0), "mavlink"

        if available < 2:
            return None, "msp"
        version = self.pending[offset + 1]
        if version not in (ord("M"), ord("X")):
            return 0, None
        if available < 3:
            return None, "msp"
        if self.pending[offset + 2] not in b"<>!":
            return 0, None
        if version == ord("X"):
            if available < 8:
                return None, "msp"
            size = self.pending[offset + 6] | (self.pending[offset + 7] << 8)
            return (9 + size if size <= 512 else 0), "msp"
        if available < 5:
            return None, "msp"
        size = self.pending[offset + 3]
        if size < 255:
            return 6 + size, "msp"
        if available < 7:
            return None, "msp"
        size = self.pending[offset + 5] | (self.pending[offset + 6] << 8)
        return (8 + size if 255 <= size <= 518 else 0), "msp"


class ClientSession:
    """Represents a connected Betaflight client (raw TCP or WebSocket)."""

    def __init__(self, sock, addr, mode, protocol=None):
        self.sock = sock
        self.addr = addr
        self.mode = mode  # "tcp" or "ws"
        self.send_lock = threading.Lock()
        self.closed = False
        self.protocol = protocol
        self.frames = ProtocolFrameStream() if protocol else None
        self.outgoing = Queue(maxsize=128) if protocol else None

    def send_data(self, data):
        if self.closed or not data:
            return False
        try:
            with self.send_lock:
                if self.mode == "ws":
                    self.sock.sendall(build_ws_frame(0x2, data))
                else:
                    self.sock.sendall(data)
            return True
        except OSError:
            return False

    def queue_data(self, data):
        try:
            self.outgoing.put_nowait(data)
            return True
        except Full:
            return False

    def send_queued_data(self):
        while not self.closed:
            try:
                data = self.outgoing.get(timeout=0.1)
            except Empty:
                continue
            if not self.send_data(data):
                self.close()
                return

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            if self.protocol:
                self.sock.shutdown(socket.SHUT_RDWR)
            elif self.mode == "ws":
                with self.send_lock:
                    self.sock.sendall(build_ws_frame(0x8, b""))
        except OSError:
            pass
        try:
            self.sock.close()
        except OSError:
            pass


class SerialBetaflightProxy:
    """Bridges a hot-pluggable serial port to a log file, host debugger, and TCP/WS clients."""

    def __init__(
        self,
        target_port,
        target_baud,
        log_file,
        raw_file=None,
        echo_stdout=True,
        quiet_hex=False,
        stall_sec=2.2,
        serial_opener=None,
        port_lister=None,
        retry_interval=0.5,
        dual_usb=False,
        mavlink_logger=None,
    ):
        self.target_port = normalize_serial_port(target_port) or DEFAULT_SERIAL_PORT
        self.target_baud = int(target_baud)
        self.log_file = log_file
        self.raw_file = raw_file
        self.echo_stdout = echo_stdout
        self.quiet_hex = quiet_hex
        self.serial_opener = serial_opener or default_serial_opener
        self.port_lister = port_lister or format_available_ports
        self.retry_interval = retry_interval
        self.tracker = StreamFrameTracker(stall_quiet_sec=stall_sec)

        self.stop_event = threading.Event()
        self.log_lock = threading.Lock()
        self.ser_state_lock = threading.Lock()
        self.ser_write_lock = threading.Lock()
        self.client_lock = threading.Lock()

        self.ser = None
        self.active_port = None
        self.active_baud = None
        self.reconnect_requested = True
        self.active_client = None
        self.protocol_clients = {}
        self.serial_frames = ProtocolFrameStream() if dual_usb else None
        self.mavlink_logger = mavlink_logger

    def get_active_serial(self):
        with self.ser_state_lock:
            return self.ser, self.active_port, self.active_baud

    def get_target(self):
        with self.ser_state_lock:
            return self.target_port, self.target_baud

    def switch_port(self, new_port, new_baud=None):
        """Request immediate switch to another serial port (and optional baud rate)."""
        new_port = normalize_serial_port(new_port)
        if not new_port:
            return
        with self.ser_state_lock:
            self.target_port = new_port
            if new_baud is not None:
                self.target_baud = int(new_baud)
            baud = self.target_baud
            self.reconnect_requested = True
        self.log_event(f"[PORT SWITCH REQUESTED] Target={new_port} @ {baud}")

    def set_baud(self, new_baud):
        """Request baud rate change on the current target serial port."""
        with self.ser_state_lock:
            self.target_baud = int(new_baud)
            port = self.target_port
            self.reconnect_requested = True
        self.log_event(f"[BAUD CHANGE REQUESTED] Target={port} @ {int(new_baud)}")

    def log_event(self, text):
        line = f"[{now_ts()}] {text}\n"
        with self.log_lock:
            self.log_file.write(line.encode("utf-8", errors="replace"))
            self.log_file.flush()
            if self.echo_stdout:
                sys.stdout.write(line)
                sys.stdout.flush()

    def _emit_events(self, events, raw_text=""):
        for ev in events:
            if ev.kind == "INA219" and ev.summary not in raw_text:
                self.log_event(ev.summary)
            if ev.alert or ev.kind in ("MSP_DEBUG", "HBHEX", "T2FRZ", "TRAP_PANIC"):
                self.log_event(ev.summary)

    def log_traffic(self, direction, data):
        if not data:
            return
        msp_info = describe_msp_packets(data)
        events = self.tracker.feed(direction, data)
        raw_text = ""

        with self.log_lock:
            if direction == "RX" and self.raw_file is not None:
                self.raw_file.write(data)
                self.raw_file.flush()

            if direction == "RX" and is_mostly_printable_text(data):
                text = data.decode("utf-8", errors="replace")
                raw_text = text
                entry = f"[{now_ts()}] [RX <- {self.active_port or 'SERIAL'} {len(data)}B TEXT]\n{text}"
                if not text.endswith("\n"):
                    entry += "\n"
                self.log_file.write(entry.encode("utf-8", errors="replace"))
                self.log_file.flush()
                if self.echo_stdout:
                    sys.stdout.write(text)
                    sys.stdout.flush()
            else:
                hex_str = " ".join(f"{b:02X}" for b in data)
                ascii_str = format_ascii_preview(data)
                tag = f" {msp_info}" if msp_info else ""
                entry = (
                    f"[{now_ts()}] [{direction} {len(data)}B{tag}]\n"
                    f"  HEX  : {hex_str}\n"
                    f"  ASCII: {ascii_str}\n"
                )
                self.log_file.write(entry.encode("utf-8", errors="replace"))
                self.log_file.flush()
                if self.echo_stdout and not self.quiet_hex:
                    sys.stdout.write(entry)
                    sys.stdout.flush()

        self._emit_events(events, raw_text)

    def write_serial(self, data, source_label="PROXY"):
        if not data:
            return False
        ser, port, _ = self.get_active_serial()
        if ser is None:
            target_port, _ = self.get_target()
            if self.mavlink_logger is not None:
                self.mavlink_logger.event("serial_tx_unavailable", port=target_port, source=source_label, byte_count=len(data))
            self.log_traffic(f"TX DROPPED (NO SERIAL {target_port}) <- {source_label}", data)
            return False

        self.log_traffic(f"TX({port}) <- {source_label}", data)
        try:
            with self.ser_write_lock:
                written = ser.write(data)
                if self.mavlink_logger is not None:
                    self.mavlink_logger.capture("TX", data[:written])
                if written is not None and written != len(data):
                    raise OSError(f"Short serial write ({written}/{len(data)} bytes)")
                ser.flush()
            return True
        except Exception as exc:
            if self.mavlink_logger is not None:
                self.mavlink_logger.event("serial_tx_error", port=port, source=source_label, error=str(exc), byte_count=len(data))
            self.log_event(f"[SERIAL WRITE ERROR] {port}: {exc}")
            with self.ser_state_lock:
                self.reconnect_requested = True
            return False

    def set_client(self, session, protocol=None):
        with self.client_lock:
            if protocol:
                old = self.protocol_clients.get(protocol)
                self.protocol_clients[protocol] = session
            else:
                old = self.active_client
                self.active_client = session
        if old is not None:
            old.close()

    def clear_client(self, session):
        with self.client_lock:
            if session.protocol:
                if self.protocol_clients.get(session.protocol) is session:
                    del self.protocol_clients[session.protocol]
            elif self.active_client is session:
                self.active_client = None

    def forward_serial_data(self, data):
        if self.serial_frames is not None:
            for protocol, frame in self.serial_frames.feed(data):
                with self.client_lock:
                    client = self.protocol_clients.get(protocol)
                if client is not None and not client.queue_data(frame):
                    self.clear_client(client)
                    client.close()
            return

        with self.client_lock:
            client = self.active_client
        if client is not None and not client.send_data(data):
            self.clear_client(client)
            client.close()

    def forward_client_data(self, session, data):
        source = session.mode.upper()
        if session.frames is None:
            self.write_serial(data, source_label=source)
            return
        for protocol, frame in session.frames.feed(data):
            if protocol == session.protocol:
                self.write_serial(frame, source_label=f"{source}/{protocol.upper()}")

    def _close_current_serial(self):
        with self.ser_state_lock:
            ser = self.ser
            self.ser = None
            self.active_port = None
            self.active_baud = None
        if ser is not None:
            if self.mavlink_logger is not None:
                self.mavlink_logger.event("serial_disconnected")
            try:
                ser.close()
            except Exception:
                pass

    def stall_watchdog_loop(self):
        while not self.stop_event.is_set():
            dump = self.tracker.check_stall()
            if dump:
                self.log_event(dump)
            self.stop_event.wait(0.25)

    def serial_reader_loop(self):
        last_wait_msg = None
        while not self.stop_event.is_set():
            with self.ser_state_lock:
                need_reconnect = self.reconnect_requested or (self.ser is None)
                target_port = self.target_port
                target_baud = self.target_baud

            if need_reconnect:
                if self.ser is not None:
                    old_port = self.active_port
                    self._close_current_serial()
                    self.log_event(f"[SERIAL CLOSED] Closed {old_port}")

                with self.ser_state_lock:
                    self.reconnect_requested = False

                try:
                    new_ser = self.serial_opener(target_port, target_baud)
                    with self.ser_state_lock:
                        if self.target_port != target_port or self.target_baud != target_baud:
                            self.reconnect_requested = True
                            new_ser.close()
                            continue
                        if self.mavlink_logger is not None:
                            self.mavlink_logger.event("serial_connected", port=target_port, baud=target_baud)
                        self.ser = new_ser
                        self.active_port = target_port
                        self.active_baud = target_baud
                    last_wait_msg = None
                    self.log_event(f"[SERIAL CONNECTED] {target_port} @ {target_baud}")
                except Exception as exc:
                    avail = self.port_lister()
                    wait_sig = (target_port, target_baud, avail)
                    if last_wait_msg != wait_sig:
                        self.log_event(
                            f"[WAIT SERIAL] {target_port} @ {target_baud} unavailable ({exc}). "
                            f"Proxy still listening | Attached ports: {avail}"
                        )
                        last_wait_msg = wait_sig
                    self.stop_event.wait(self.retry_interval)
                    continue

            ser = self.ser
            if ser is None:
                continue

            try:
                pending = ser.in_waiting
                chunk = ser.read(pending if pending > 0 else 1)
                if not chunk:
                    continue

                buf = bytearray(chunk)
                deadline = time.monotonic() + 0.012
                while time.monotonic() < deadline and len(buf) < 4096 and not self.reconnect_requested:
                    more = ser.in_waiting
                    if more > 0:
                        buf.extend(ser.read(min(more, 4096 - len(buf))))
                        deadline = time.monotonic() + 0.004
                    else:
                        time.sleep(0.001)

                data = bytes(buf)
                if self.mavlink_logger is not None:
                    self.mavlink_logger.capture("RX", data)
                self.log_traffic("RX", data)

                self.forward_serial_data(data)
            except Exception as exc:
                if not self.stop_event.is_set():
                    self.log_event(f"[SERIAL DISCONNECTED] {target_port} lost ({exc}); waiting to reconnect...")
                    self._close_current_serial()
                    last_wait_msg = None
                    self.stop_event.wait(self.retry_interval)

        self._close_current_serial()

    def handle_local_command(self, raw_cmd):
        """Process interactive local proxy commands (:ports, :port, :baud, :stats, :ring, :debug, :clear, :quit)."""
        cmd_line = raw_cmd.strip()
        if cmd_line.startswith(":"):
            cmd_line = cmd_line[1:].strip()
        if not cmd_line:
            return

        parts = cmd_line.split()
        verb = parts[0].lower()

        if verb in ("ports", "list", "ls"):
            self.log_event(f"[PORTS] {self.port_lister()}")
            return

        if verb in ("status", "info"):
            ser, act_port, act_baud = self.get_active_serial()
            tgt_port, tgt_baud = self.get_target()
            state = f"CONNECTED ({act_port} @ {act_baud})" if ser else f"WAITING ({tgt_port} @ {tgt_baud})"
            with self.client_lock:
                clients = [self.active_client, *self.protocol_clients.values()]
                cli = ", ".join(
                    f"{client.protocol or client.mode} {client.addr}" for client in clients if client
                ) or "none"
            self.log_event(f"[STATUS] Serial={state} | Client={cli} | {self.tracker.format_stats()}")
            return

        if verb == "stats":
            self.log_event(self.tracker.format_stats())
            return

        if verb == "ring":
            self.log_event(self.tracker.format_ring_dump())
            return

        if verb == "clear":
            self.tracker.reset_stats()
            self.log_event("[CLEARED] Reset host wire ring and CRC/stall counters.")
            return

        if verb == "debug":
            # Poll MSP_DEBUG (cmd=254, len=0, crc=254)
            self.write_serial(bytes([0x24, 0x4D, 0x3C, 0x00, 254, 254]), source_label="PROXY_DEBUG")
            return

        if verb in ("port", "switch", "use"):
            if len(parts) < 2:
                self.log_event("[USAGE] :port <PORT> [BAUD]   (examples: :port COM5 | :port usb0 | :port /dev/ttyUSB0)")
                return
            baud = None
            if len(parts) >= 3:
                try:
                    baud = int(parts[2])
                except ValueError:
                    self.log_event(f"[ERROR] Invalid baud rate: {parts[2]}")
                    return
            self.switch_port(parts[1], baud)
            return

        if verb == "baud":
            if len(parts) < 2:
                self.log_event("[USAGE] :baud <RATE>   (example: :baud 115200)")
                return
            try:
                self.set_baud(int(parts[1]))
            except ValueError:
                self.log_event(f"[ERROR] Invalid baud rate: {parts[1]}")
            return

        if verb == "reconnect":
            with self.ser_state_lock:
                self.reconnect_requested = True
            self.log_event("[RECONNECT] Forcing serial reconnect...")
            return

        if verb in ("quit", "exit"):
            self.log_event("[STOPPING] Exit requested from console.")
            self.stop_event.set()
            return

        if verb in ("help", "?"):
            self.log_event(
                "[COMMANDS] :ports | :port <comX|usbX|/dev/tty...> [baud] | :baud <rate> | "
                ":stats | :ring | :debug | :clear | :reconnect | :status | :quit"
            )
            return

        if re.match(r"^(COM\d+|(?:tty)?USB\d+|(?:tty)?ACM\d+|ttyS\d+|/dev/\S+)$", parts[0], re.IGNORECASE):
            baud = None
            if len(parts) >= 2:
                try:
                    baud = int(parts[1])
                except ValueError:
                    self.log_event(f"[ERROR] Invalid baud rate: {parts[1]}")
                    return
            self.switch_port(parts[0], baud)
            return

        self.log_event(f"[UNKNOWN COMMAND] '{cmd_line}'. Type :help for proxy commands.")

    def keyboard_loop(self):
        if not sys.stdin or not sys.stdin.isatty():
            return

        if msvcrt is None:
            while not self.stop_event.is_set():
                try:
                    ready, _, _ = select.select([sys.stdin], [], [], 0.1)
                    if not ready:
                        continue
                    line = sys.stdin.readline()
                    if not line:
                        return
                    stripped = line.rstrip("\r\n")
                    ser, _, _ = self.get_active_serial()
                    if stripped.startswith(":") or ser is None:
                        self.handle_local_command(stripped)
                    else:
                        self.write_serial((stripped + "\r\n").encode("utf-8"), source_label="KBD")
                except Exception:
                    time.sleep(0.05)
            return

        local_mode = False
        local_buf = bytearray()

        while not self.stop_event.is_set():
            try:
                if not msvcrt.kbhit():
                    time.sleep(0.02)
                    continue

                ch = msvcrt.getch()
                if ch == b"\x03":
                    self.log_event("[STOPPING] Ctrl+C received, closing proxy...")
                    self.stop_event.set()
                    return
                if ch in (b"\x00", b"\xe0"):
                    msvcrt.getch()
                    continue

                ser, _, _ = self.get_active_serial()

                if not local_mode and (ch == b":" or ser is None):
                    local_mode = True
                    local_buf.clear()
                    sys.stdout.write("\r\nproxy> ")
                    if ch != b":":
                        if ch in (b"\r", b"\n"):
                            sys.stdout.write("\n")
                            sys.stdout.flush()
                            local_mode = False
                            continue
                        local_buf.extend(ch)
                        sys.stdout.write(ch.decode("latin1", errors="replace"))
                    else:
                        sys.stdout.write(":")
                    sys.stdout.flush()
                    continue

                if local_mode:
                    if ch in (b"\r", b"\n"):
                        sys.stdout.write("\n")
                        sys.stdout.flush()
                        cmd_str = local_buf.decode("utf-8", errors="replace")
                        local_buf.clear()
                        local_mode = False
                        self.handle_local_command(cmd_str)
                    elif ch in (b"\x08", b"\x7f"):
                        if local_buf:
                            local_buf.pop()
                            sys.stdout.write("\b \b")
                            sys.stdout.flush()
                    elif ch == b"\x1b":
                        local_buf.clear()
                        local_mode = False
                        sys.stdout.write(" [cancelled]\n")
                        sys.stdout.flush()
                    else:
                        local_buf.extend(ch)
                        sys.stdout.write(ch.decode("latin1", errors="replace"))
                        sys.stdout.flush()
                    continue

                self.write_serial(ch, source_label="KBD")
            except Exception:
                time.sleep(0.05)

    def handle_client(self, conn, addr, protocol=None):
        try:
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass

        if protocol == "mavlink":
            # A TCP client can wait for the vehicle heartbeat before sending anything.
            mode, header_bytes = "tcp", b""
        else:
            try:
                mode, header_bytes = read_http_header_block(conn, self.stop_event)
            except OSError:
                conn.close()
                return

        if mode == "eof":
            conn.close()
            return

        ws_note = ""
        if mode == "ws":
            ok, ws_info = try_ws_handshake(conn, header_bytes)
            if not ok:
                self.log_event(f"[WS HANDSHAKE REJECTED] {addr[0]}:{addr[1]} ({ws_info})")
                conn.close()
                return
            ws_note = f" {ws_info}"

        session = ClientSession(conn, addr, mode, protocol)
        self.set_client(session, protocol)
        if protocol:
            threading.Thread(target=session.send_queued_data, daemon=True).start()
        ser, act_port, act_baud = self.get_active_serial()
        ser_note = f"{act_port} @ {act_baud}" if ser else "SERIAL NOT CONNECTED YET"
        self.log_event(f"[CLIENT CONNECTED] {addr[0]}:{addr[1]} via {mode.upper()}{ws_note} ({ser_note})")

        close_reason = ""
        try:
            while not self.stop_event.is_set() and not session.closed:
                if mode == "ws":
                    opcode, payload = read_ws_frame(conn)
                    if opcode is None:
                        close_reason = " (EOF)"
                        break
                    if opcode == 0x8:
                        if len(payload) >= 2:
                            code = struct.unpack("!H", payload[:2])[0]
                            reason = payload[2:].decode("utf-8", errors="replace")
                            close_reason = f" (WS close code={code} {reason!r})"
                        else:
                            close_reason = " (WS close)"
                        break
                    if opcode == 0x9:
                        with session.send_lock:
                            conn.sendall(build_ws_frame(0xA, payload))
                        continue
                    if opcode == 0xA:
                        continue
                    if opcode in (0x0, 0x1, 0x2) and payload:
                            self.forward_client_data(session, payload)
                else:
                    ready, _, _ = select.select([conn], [], [], 0.2)
                    if not ready:
                        continue
                    data = conn.recv(4096)
                    if not data:
                        close_reason = " (EOF)"
                        break
                    self.forward_client_data(session, data)
        except OSError as exc:
            if not self.stop_event.is_set():
                self.log_event(f"[CLIENT ERROR] {addr[0]}:{addr[1]}: {exc}")
        finally:
            self.clear_client(session)
            session.close()
            self.log_event(f"[CLIENT DISCONNECTED] {addr[0]}:{addr[1]}{close_reason}")


def parse_args():
    p = argparse.ArgumentParser(
        description="Serial Monitor + Host-Offloaded Debugger + Dual-Mode (WS & TCP) Betaflight Proxy."
    )
    p.add_argument(
        "positional_port",
        nargs="?",
        default=None,
        help="Optional serial port (e.g. COM5, com9, usb0, /dev/ttyUSB0), overrides --port",
    )
    p.add_argument(
        "-p",
        "--port",
        default=DEFAULT_SERIAL_PORT,
        help=f"Initial serial port: comX, usbX, or device path (default: {DEFAULT_SERIAL_PORT})",
    )
    p.add_argument(
        "-b",
        "--baud",
        type=int,
        default=DEFAULT_BAUD,
        help=f"Baud rate (default: {DEFAULT_BAUD})",
    )
    p.add_argument(
        "--listen-host",
        default=DEFAULT_LISTEN_HOST,
        help=f"Proxy bind address (default: {DEFAULT_LISTEN_HOST})",
    )
    p.add_argument(
        "-l",
        "--listen-port",
        type=int,
        default=DEFAULT_LISTEN_PORT,
        help=f"Proxy TCP/WebSocket port (default: {DEFAULT_LISTEN_PORT})",
    )
    p.add_argument(
        "--mavlink-port",
        type=int,
        help="Also serve Mission Planner on a separate raw TCP port for shared MSP/MAVLink firmware",
    )
    p.add_argument(
        "--mavlink-log",
        action="store_true",
        help="Save a bidirectional MAVLink flight journal (mavlink_flight.jsonl, requires pymavlink)",
    )
    p.add_argument(
        "--log-dir",
        default=None,
        help="Parent directory for per-session log folders (default: scripts/proxy_logs/)",
    )
    p.add_argument(
        "-o",
        "--out",
        default=None,
        help="Explicit output log file path (creates missing parent directories)",
    )
    p.add_argument(
        "--raw",
        action="store_true",
        help="Also save raw unmodified serial RX bytes as raw_rx.bin in the session folder",
    )
    p.add_argument(
        "--raw-out",
        default=None,
        help="Explicit file path to dump raw unmodified serial RX bytes",
    )
    p.add_argument(
        "--quiet-hex",
        action="store_true",
        help="Log full HEX/ASCII traffic to file while keeping stdout focused on events/alerts/text",
    )
    p.add_argument(
        "--stall-sec",
        type=float,
        default=2.2,
        help="Quiet MSP stall alert threshold in seconds (default: 2.2)",
    )
    p.add_argument(
        "--list",
        action="store_true",
        help="List currently available serial ports and exit",
    )
    return p.parse_args()


def main():
    args = parse_args()
    if args.list:
        print(f"Available serial ports: {format_available_ports()}")
        return

    if serial is None:
        print("ERROR: pyserial is required. Install with: pip install pyserial", file=sys.stderr)
        sys.exit(1)

    initial_port = normalize_serial_port(args.positional_port or args.port) or DEFAULT_SERIAL_PORT
    log_path, raw_path, session_dir = prepare_output_files(
        initial_port,
        out_path=args.out,
        log_root=args.log_dir,
        enable_raw=args.raw,
        raw_out=args.raw_out,
    )

    listeners = {}
    with_mavlink = args.mavlink_port is not None
    endpoints = [(args.listen_port, "msp" if with_mavlink else None)]
    if with_mavlink:
        endpoints.append((args.mavlink_port, "mavlink"))
    for port, protocol in endpoints:
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind((args.listen_host, port))
        listener.listen(4)
        listeners[listener] = protocol

    raw_f = open(raw_path, "wb") if raw_path else None
    with open(log_path, "wb") as log_f:
        mavlink_logger = None
        if args.mavlink_log:
            from mavlink_ground_logger import MavlinkGroundLogger

            try:
                mavlink_logger = MavlinkGroundLogger(
                    os.path.join(session_dir, "mavlink_flight.jsonl"), ProtocolFrameStream,
                )
            except (ImportError, OSError) as exc:
                sys.exit(f"Could not open MAVLink flight journal: {exc}. Install pymavlink if missing.")
        proxy = SerialBetaflightProxy(
            initial_port,
            args.baud,
            log_f,
            raw_file=raw_f,
            echo_stdout=True,
            quiet_hex=args.quiet_hex,
            stall_sec=args.stall_sec,
            dual_usb=with_mavlink,
            mavlink_logger=mavlink_logger,
        )
        proxy.log_event(
            f"[PROXY READY] Target={initial_port} @ {args.baud} | Folder={session_dir} | Log={log_path}"
        )
        proxy.log_event(
            f"[CONNECT URL] Betaflight Web App (Manual Mode): ws://{args.listen_host}:{args.listen_port}"
        )
        proxy.log_event(
            f"[CONNECT URL] Betaflight Desktop (Manual):      tcp://{args.listen_host}:{args.listen_port}"
        )
        if with_mavlink:
            proxy.log_event(f"[CONNECT URL] Mission Planner (TCP): {args.listen_host}:{args.mavlink_port}")
        if mavlink_logger is not None:
            proxy.log_event(f"[MAVLINK JOURNAL] {mavlink_logger.path}")
        proxy.log_event(
            "[COMMANDS] :ports | :port COM5 / usb0 | :stats | :ring | :debug | :clear | Ctrl+C to quit"
        )

        rx_thread = threading.Thread(target=proxy.serial_reader_loop, daemon=True)
        kbd_thread = threading.Thread(target=proxy.keyboard_loop, daemon=True)
        wd_thread = threading.Thread(target=proxy.stall_watchdog_loop, daemon=True)
        rx_thread.start()
        kbd_thread.start()
        wd_thread.start()

        try:
            while not proxy.stop_event.is_set():
                ready, _, _ = select.select(listeners, [], [], 0.5)
                for listener in ready:
                    conn, addr = listener.accept()
                    threading.Thread(
                        target=proxy.handle_client, args=(conn, addr, listeners[listener]), daemon=True,
                    ).start()
        except KeyboardInterrupt:
            proxy.log_event("[STOPPING] Ctrl+C received, closing proxy...")
        finally:
            proxy.log_event(proxy.tracker.format_stats())
            proxy.stop_event.set()
            for listener, protocol in listeners.items():
                proxy.set_client(None, protocol)
                listener.close()
            rx_thread.join(timeout=1.5)
            wd_thread.join(timeout=1.0)
            if raw_f is not None:
                raw_f.close()
            mavlink_path = None
            if mavlink_logger is not None:
                error = mavlink_logger.close()
                mavlink_path = mavlink_logger.path
                if error:
                    proxy.log_event(f"[MAVLINK JOURNAL INCOMPLETE] {error}")
            print(f"\n{format_saved_logs_summary([log_path, raw_path, mavlink_path])}", flush=True)


if __name__ == "__main__":
    main()
