#!/usr/bin/env python3
"""Save raw ER8 UART1 bytes and display CRSF observations on the host."""

import argparse
import binascii
import collections
import contextlib
from datetime import datetime, timezone
import json
from pathlib import Path
import struct
import sys
import time


HOST_BAUD = 576000
HEADER = struct.Struct('<BBIIH')
UART_COUNTERS = struct.Struct('<6I')
TRAP = struct.Struct('<4I')
MAX_PAYLOAD = 256
MAX_RECORD = HEADER.size + MAX_PAYLOAD + 2
MAX_ENCODED = MAX_RECORD + MAX_RECORD // 254 + 1
UART_FIELDS = ('rx_bytes', 'overrun_events', 'parity_errors', 'framing_errors',
               'break_events', 'dropped_bytes')
LINK_MAX_AGE_MS = 2000
RC_MAX_AGE_MS = 1000


def decode_record(encoded):
    """Validate a single COBS record before trusting its data or counters."""
    decoded = bytearray()
    offset = 0
    while offset < len(encoded):
        count = encoded[offset]
        end = offset + count
        if not count or end > len(encoded):
            raise ValueError('invalid COBS block')
        decoded.extend(encoded[offset + 1:end])
        if end != len(encoded) and count != 255:
            decoded.append(0)
        offset = end

    if not HEADER.size + 2 <= len(decoded) <= MAX_RECORD:
        raise ValueError('invalid record size')
    version, kind, sequence, board_ms, length = HEADER.unpack_from(decoded)
    if version != 1 or length != len(decoded) - HEADER.size - 2:
        raise ValueError('invalid version or payload length')
    if binascii.crc_hqx(decoded[:-2], 0xFFFF) != int.from_bytes(decoded[-2:], 'little'):
        raise ValueError('invalid record CRC')
    if kind == 1:
        if not 1 <= length <= MAX_PAYLOAD:
            raise ValueError('invalid raw block length')
    elif {0: 0, 2: UART_COUNTERS.size, 3: UART_COUNTERS.size, 4: TRAP.size}.get(kind) != length:
        raise ValueError('invalid record type or size')
    return kind, sequence, board_ms, decoded[HEADER.size:-2]


def crsf_crc(data):
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = ((crc << 1) ^ (0xD5 if crc & 0x80 else 0)) & 0xFF
    return crc


def signed_byte(value):
    return value - 256 if value >= 128 else value


class CaptureSession:
    def __init__(self, raw_output, hex_output=None):
        self._raw_output = raw_output
        self._hex_output = hex_output
        self._bridge = bytearray()
        self._discard_record = False
        self._previous_sequence = None
        self._crsf = bytearray()
        self._frame_counts = collections.Counter()
        self._raw_bytes = 0
        self._bridge_errors = 0
        self._missing_records = 0
        self._crsf_length_errors = 0
        self._crsf_crc_errors = 0
        self._board_ms = None
        self._boot_seen = False
        self._reset_live()

    def _reset_live(self):
        self._uart = None
        self._trap = None
        self._crsf.clear()
        self._serial_seen = False
        self._crsf_seen = False
        self._latest_hex = ''
        self._channels = None
        self._rc_time = None
        self._link = None
        self._link_time = None

    def _bridge_error(self):
        self._bridge_errors += 1
        self._crsf.clear()

    def feed(self, data, *, now_ms):
        chunks = data.split(b'\0')
        for index, chunk in enumerate(chunks):
            if not self._discard_record:
                if len(self._bridge) + len(chunk) > MAX_ENCODED:
                    self._bridge_error()
                    self._bridge.clear()
                    self._discard_record = True
                else:
                    self._bridge.extend(chunk)
            if index == len(chunks) - 1:
                break
            if self._bridge:
                self._consume_record(self._bridge, now_ms)
                self._bridge.clear()
            self._discard_record = False

    def _consume_record(self, encoded, now_ms):
        try:
            kind, sequence, self._board_ms, payload = decode_record(encoded)
        except ValueError:
            self._bridge_error()
            return

        if kind == 0:
            self._boot_seen = True
            self._reset_live()
        elif self._previous_sequence is not None:
            missing = (sequence - self._previous_sequence - 1) & 0xFFFFFFFF
            if missing:
                self._crsf.clear()
                if missing < 0x80000000:
                    self._missing_records += missing
                else:
                    self._bridge_errors += 1
        self._previous_sequence = sequence

        if kind == 1:
            self._raw_output.write(payload)
            self._raw_output.flush()
            if self._hex_output is not None:
                self._hex_output.write(f'{self._board_ms:>10}  {payload.hex(" ")}\n')
            self._raw_bytes += len(payload)
            self._serial_seen = True
            self._latest_hex = payload[-32:].hex(' ')
            self._crsf.extend(payload)
            self._parse_crsf(now_ms)
        elif kind in (2, 3):
            uart = dict(zip(UART_FIELDS, UART_COUNTERS.unpack(payload)))
            if kind == 3 or any(
                uart[field] != (self._uart or {}).get(field, 0)
                for field in ('overrun_events', 'dropped_bytes')
            ):
                self._crsf.clear()
            self._uart = uart
        elif kind == 4:
            self._crsf.clear()
            self._trap = dict(zip(('mcause', 'mepc', 'mtval', 'ra'), TRAP.unpack(payload)))

    def _parse_crsf(self, now_ms):
        while self._crsf:
            sync = self._crsf.find(b'\xc8')
            if sync < 0:
                self._crsf.clear()
                return
            if sync:
                del self._crsf[:sync]
            if len(self._crsf) < 2:
                return
            length = self._crsf[1]
            if not 2 <= length <= 62:
                self._crsf_length_errors += 1
                del self._crsf[0]
                continue
            end = length + 2
            if len(self._crsf) < end:
                return
            if crsf_crc(self._crsf[2:end - 1]) != self._crsf[end - 1]:
                self._crsf_crc_errors += 1
                del self._crsf[0]
                continue
            kind = self._crsf[2]
            self._decode_frame(kind, self._crsf[3:end - 1], now_ms)
            del self._crsf[:end]

    def _decode_frame(self, kind, payload, now_ms):
        self._frame_counts[kind] += 1
        self._crsf_seen = True
        if kind == 0x16 and len(payload) in (22, 23):
            bits = int.from_bytes(payload[:22], 'little')
            self._channels = [(bits >> (11 * channel)) & 0x7FF for channel in range(16)]
            self._rc_time = now_ms
        elif kind == 0x14 and len(payload) == 10:
            self._link = {
                'uplink_rssi_dbm': [-payload[0], -payload[1]],
                'uplink_lq': payload[2],
                'uplink_snr_db': signed_byte(payload[3]),
                'active_antenna': payload[4],
                'rf_mode': payload[5],
                'tx_power_index': payload[6],
                'downlink_rssi_dbm': -payload[7],
                'downlink_lq': payload[8],
                'downlink_snr_db': signed_byte(payload[9]),
            }
            self._link_time = now_ms

    def snapshot(self, *, now_ms):
        rc_age = None if self._rc_time is None else now_ms - self._rc_time
        link_age = None if self._link_time is None else now_ms - self._link_time
        rc_active = rc_age is not None and rc_age < RC_MAX_AGE_MS and self._trap is None
        if rc_active:
            state = 'rc_active'
        elif self._rc_time is not None:
            state = 'rc_stale'
        elif self._crsf_seen:
            state = 'crsf_seen'
        elif self._serial_seen:
            state = 'serial_unrecognized'
        else:
            state = 'no_data'
        return {
            'state': state,
            'channels': self._channels if rc_active else None,
            'rc_age_ms': rc_age,
            'link': self._link if link_age is not None and link_age < LINK_MAX_AGE_MS else None,
            'link_age_ms': link_age,
            'frame_counts': dict(self._frame_counts),
            'uart': self._uart,
            'raw_bytes': self._raw_bytes,
            'latest_hex': self._latest_hex,
            'bridge_errors': self._bridge_errors,
            'missing_records': self._missing_records,
            'crsf_length_errors': self._crsf_length_errors,
            'crsf_crc_errors': self._crsf_crc_errors,
            'board_ms': self._board_ms,
            'boot_seen': self._boot_seen,
            'trap': self._trap,
        }


def monotonic_ms():
    return time.monotonic_ns() // 1_000_000


def run_capture(bridge, session, status_output):
    next_status = 0
    while True:
        data = bridge.read(min(bridge.in_waiting or 1, 8192))
        now = monotonic_ms()
        if data:
            session.feed(data, now_ms=now)
        if now >= next_status:
            status = session.snapshot(now_ms=now)
            status['time'] = datetime.now(timezone.utc).isoformat(timespec='milliseconds')
            line = json.dumps(status, separators=(',', ':'))
            status_output.write(line + '\n')
            status_output.flush()
            print(line, flush=True)
            if status['trap'] is not None:
                return 1
            next_status = now + 1000


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port', help='ARIES USB serial port (for example COM9 or /dev/ttyUSB0)')
    parser.add_argument('--output-dir', type=Path, help='new directory for this capture')
    parser.add_argument('--hex', action='store_true', help='also write timestamped raw hex blocks')
    args = parser.parse_args()
    try:
        import serial
    except ImportError:
        parser.exit(2, 'Install pyserial with python -m pip install pyserial.\n')

    output_dir = args.output_dir or Path('receiver_capture_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    try:
        with contextlib.ExitStack() as stack:
            bridge = serial.Serial(baudrate=HOST_BAUD, timeout=0.1)
            bridge.dtr = False
            bridge.rts = False
            bridge.port = args.port
            stack.enter_context(bridge)
            output_dir.mkdir(parents=True, exist_ok=False)
            raw = stack.enter_context((output_dir / 'uart1_raw.bin').open('wb'))
            status = stack.enter_context((output_dir / 'status.jsonl').open('w', encoding='utf-8'))
            hex_output = None
            if args.hex:
                hex_output = stack.enter_context((output_dir / 'uart1_raw.hex').open('w', encoding='ascii'))
            print(f'Capturing {args.port} at {HOST_BAUD} baud to {output_dir}', file=sys.stderr)
            return run_capture(bridge, CaptureSession(raw, hex_output), status)
    except KeyboardInterrupt:
        return 0
    except OSError as error:
        print(f'Capture stopped: {error}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
