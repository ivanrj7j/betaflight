#!/usr/bin/env python3
"""Phase 8 MAVLink 2 checks over the bench proxy, direct serial, or UDP/TCP."""

import argparse
import math
import os
import struct
import sys
import time
from dataclasses import dataclass, replace
from datetime import datetime
from pathlib import Path

# Bench configuration in logs/dev/opt_phase_08_mavlink_and_mission_staging.md.
DEFAULT_ENDPOINT = "ws://127.0.0.1:5761"
DEFAULT_BAUD = 115200

TELEMETRY = {"HEARTBEAT", "SYS_STATUS", "ATTITUDE", "GPS_RAW_INT",
             "GLOBAL_POSITION_INT", "MISSION_CURRENT"}

ARIES_LOG_RECORD_STRUCT = struct.Struct("<BBHIhhhhhBBiiiBB")
ARIES_LOG_RECORD_MAGIC = 0x52
ARIES_LOG_SCHEMA_VERSION = 1


@dataclass(frozen=True)
class AriesLogRecord:
    record_type: int
    version: int
    valid_flags: int
    time_us: int
    roll_decideg: int
    pitch_decideg: int
    yaw_decideg: int
    vbat_cv: int
    curr_ca: int
    flight_mode: int
    armed_state: int
    lat_1e7: int
    lon_1e7: int
    alt_cm: int
    mission_wp: int
    failsafe_phase: int


def decode_aries_log_records(payload):
    check(len(payload) % ARIES_LOG_RECORD_STRUCT.size == 0,
          f"log payload size {len(payload)} is not a multiple of {ARIES_LOG_RECORD_STRUCT.size}")
    records = []
    for offset in range(0, len(payload), ARIES_LOG_RECORD_STRUCT.size):
        fields = ARIES_LOG_RECORD_STRUCT.unpack_from(payload, offset)
        rec = AriesLogRecord(*fields)
        check(rec.record_type == ARIES_LOG_RECORD_MAGIC,
              f"unexpected record magic 0x{rec.record_type:02X} at byte {offset}")
        check(rec.version == ARIES_LOG_SCHEMA_VERSION,
              f"unexpected record version {rec.version} at byte {offset}")
        records.append(rec)
    return records


class CheckError(Exception):
    pass


def check(condition, detail):
    if not condition:
        raise CheckError(detail)


class SessionLog:
    def __enter__(self):
        directory = Path("pymavlink_logs")
        directory.mkdir(exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.path = directory / f"pymavlink_log_{stamp}.log"
        self.file = self.path.open("x", encoding="utf-8", buffering=1)
        self.tx_bytes = 0
        self.rx_bytes = 0
        return self

    def __exit__(self, *_):
        self.file.close()

    def event(self, message, *, echo=True):
        stamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        line = f"[{stamp}] {message}"
        print(line, file=self.file)
        if echo:
            print(line, flush=True)

    def traffic(self, direction, data):
        if not data:
            return
        if direction == "TX":
            self.tx_bytes += len(data)
        else:
            self.rx_bytes += len(data)
        escaped = "".join(chr(byte) if 32 <= byte <= 126 else f"\\x{byte:02X}" for byte in data)
        self.event(f"[{direction} {len(data)}B]\n  HEX  : {data.hex(' ').upper()}\n  ASCII: {escaped}", echo=False)

    def trace_transport(self, link, *, raw_rx):
        write = link.write

        def traced_write(data):
            self.traffic("TX", data)
            return write(data)

        link.write = traced_write
        if raw_rx:
            recv = link.recv

            def traced_recv(count):
                data = recv(count)
                self.traffic("RX", data)
                return data

            link.recv = traced_recv


class ProxyWebSocket:
    """Expose the binary serial stream from com_proxy.py to pymavlink."""

    def __init__(self, endpoint, protocol, args, log):
        try:
            import websocket
        except ImportError as error:
            raise CheckError("Install websocket-client on the host to use ws:// or wss://") from error

        self.websocket = websocket
        self.log = log
        self.mav = protocol.MAVLink(self, srcSystem=args.source_system, srcComponent=args.source_component)
        self.mav.robust_parsing = True
        try:
            self.socket = websocket.create_connection(endpoint, timeout=args.timeout, subprotocols=["binary"])
        except websocket.WebSocketException as error:
            raise CheckError(f"WebSocket connection to {endpoint} failed: {error}") from error

    def write(self, data):
        try:
            self.socket.send_binary(bytes(data))
        except self.websocket.WebSocketException as error:
            raise CheckError(f"Proxy WebSocket send failed: {error}") from error

    def recv_match(self, *, blocking, timeout):
        if not blocking:
            raise ValueError("ProxyWebSocket requires a bounded blocking read")
        deadline = time.monotonic() + timeout
        while True:
            # One WebSocket message can contain several MAVLink frames.
            message = self.mav.parse_char(b"")
            if message is not None:
                return message
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            self.socket.settimeout(remaining)
            try:
                payload = self.socket.recv()
            except self.websocket.WebSocketTimeoutException:
                return None
            except self.websocket.WebSocketException as error:
                raise CheckError(f"Proxy WebSocket receive failed: {error}") from error
            if payload == "":
                raise CheckError("Proxy WebSocket closed")
            if not isinstance(payload, bytes):
                raise CheckError("Proxy WebSocket sent a text message instead of serial bytes")
            self.log.traffic("RX", payload)
            message = self.mav.parse_char(payload)
            if message is not None:
                return message

    def close(self):
        self.socket.close()


@dataclass(frozen=True)
class Item:
    frame: int
    command: int
    x: int
    y: int
    z: float
    params: tuple = (0.0, 0.0, 0.0, 0.0)
    current: int = 0
    autocontinue: int = 1

    @classmethod
    def from_message(cls, msg):
        return cls(msg.frame, msg.command, msg.x, msg.y, msg.z,
                   (msg.param1, msg.param2, msg.param3, msg.param4),
                   msg.current, msg.autocontinue)


def _crc8_dvb_s2(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


class Suite:
    def __init__(self, link, protocol, args, log):
        self.link, self.m, self.args = link, protocol, args
        self.target = None
        self.last_heartbeat = None
        self.next_heartbeat = 0.0
        self.failures = 0
        self.bad_frames = 0
        self.rx_bytes = 0
        self._msp_buf = bytearray()
        self._marker_tail = b""
        self._hbhex_seen = False
        self._t2frz_seen = False
        self._cli_marker_seen = False
        self._valid_msp_seen = False
        self._other_autopilots = []
        self.log = log

    def _record_other_autopilot(self, source):
        label = f"{source[0]}:{source[1]}"
        if label not in self._other_autopilots:
            self._other_autopilots.append(label)

    def _scan_unparsed_bytes(self, raw):
        if not raw:
            return
        self.rx_bytes += len(raw)
        window = self._marker_tail + raw
        if b"[HBHEX" in window:
            self._hbhex_seen = True
        if b"[T2FRZ" in window:
            self._t2frz_seen = True
        if b"\x02\x03" in window:
            self._cli_marker_seen = True
        self._marker_tail = window[-64:]

        self._msp_buf.extend(raw)
        buf = self._msp_buf
        while buf:
            dollar = buf.find(0x24)
            if dollar < 0:
                buf.clear()
                break
            if dollar > 0:
                del buf[:dollar]
            if len(buf) < 3:
                break
            if buf[1] == 0x4D and buf[2] in (0x3C, 0x3E, 0x21):
                if len(buf) < 5:
                    break
                length = buf[3]
                total = 6 + length
                if len(buf) < total:
                    break
                crc = 0
                for byte in buf[3 : 5 + length]:
                    crc ^= byte
                if crc == buf[5 + length]:
                    self._valid_msp_seen = True
                    del buf[:total]
                else:
                    del buf[:1]
            elif buf[1] == 0x58 and buf[2] in (0x3C, 0x3E, 0x21):
                if len(buf) < 8:
                    break
                length = buf[6] | (buf[7] << 8)
                if length > 4096:
                    del buf[:1]
                    continue
                total = 9 + length
                if len(buf) < total:
                    break
                if _crc8_dvb_s2(buf[3 : 8 + length]) == buf[8 + length]:
                    self._valid_msp_seen = True
                    del buf[:total]
                else:
                    del buf[:1]
            else:
                del buf[:1]
        if len(buf) > 4096:
            del buf[:-512]

    def _timeout_message(self, kinds):
        waiting = ", ".join(sorted(kinds))
        if "HEARTBEAT" not in kinds or self.target is not None:
            return f"waiting for {waiting}"
        expected_sys = "*" if self.args.target_system is None else str(self.args.target_system)
        expected = f"{expected_sys}:{self.args.target_component}"
        if self._other_autopilots:
            seen = ", ".join(self._other_autopilots)
            return f"waiting for HEARTBEAT from {expected}: observed autopilot heartbeat(s) from {seen} instead"
        evidence = []
        if self._valid_msp_seen:
            evidence.append("valid MSP reply frame(s)")
        if self._hbhex_seen:
            evidence.append("[HBHEX] diagnostic traffic")
        if self._t2frz_seen:
            evidence.append("[T2FRZ] diagnostic traffic")
        if self._cli_marker_seen:
            evidence.append("CLI delimiters 02 03")
        if evidence:
            summary = evidence[0] if len(evidence) == 1 else f"{', '.join(evidence[:-1])} and {evidence[-1]}"
            return f"waiting for HEARTBEAT: received {summary} instead of MAVLink (check firmware profile)"
        if self.rx_bytes == 0:
            return "waiting for HEARTBEAT: no serial bytes received (0 bytes observed)"
        return f"waiting for HEARTBEAT: received {self.rx_bytes} unclassified byte(s) without a valid heartbeat"

    def receive(self, kinds, timeout=None, addressed=False, predicate=lambda msg: True, heartbeat=True):
        deadline = time.monotonic() + (self.args.timeout if timeout is None else timeout)
        while time.monotonic() < deadline:
            now = time.monotonic()
            if heartbeat and now >= self.next_heartbeat:
                self.link.mav.heartbeat_send(self.m.MAV_TYPE_GCS, self.m.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                self.next_heartbeat = now + 1
            msg = self.link.recv_match(blocking=True, timeout=min(0.2, deadline - now))
            if msg is None:
                continue
            kind = msg.get_type()
            if kind == "BAD_DATA":
                self.bad_frames += 1
                raw = bytes(getattr(msg, "data", b"") or b"")
                self._scan_unparsed_bytes(raw)
                self.log.event(f"[BAD DATA] {msg}", echo=False)
                continue
            raw_msg = getattr(msg, "get_msgbuf", lambda: b"")() or b""
            self.rx_bytes += len(raw_msg)
            source = (msg.get_srcSystem(), msg.get_srcComponent())
            self.log.event(f"[RX {source[0]}:{source[1]}] {msg}", echo=False)
            if self.target is None:
                if kind != "HEARTBEAT" or msg.type == self.m.MAV_TYPE_GCS:
                    continue
                if self.args.target_system is not None and source[0] != self.args.target_system:
                    self._record_other_autopilot(source)
                    continue
                if source[1] != self.args.target_component:
                    self._record_other_autopilot(source)
                    continue
                self.target = source
                self.log.event(f"[TARGET] MAVLink heartbeat from {source[0]}:{source[1]}")
            if source != self.target:
                continue
            if kind == "HEARTBEAT":
                self.last_heartbeat = msg
            if kind not in kinds or not predicate(msg):
                continue
            if addressed and (msg.target_system, msg.target_component) != (
                    self.args.source_system, self.args.source_component):
                continue
            check(msg.get_msgbuf()[0] == 0xFD, f"{kind} was not MAVLink 2")
            return msg
        raise TimeoutError(self._timeout_message(kinds))

    def run(self, name, case):
        try:
            case()
            self.log.event(f"[PASS] {name}")
            return True
        except (CheckError, TimeoutError) as error:
            self.failures += 1
            self.log.event(f"[FAIL] {name} - {error}")
            return False

    def telemetry(self):
        observed = {}
        deadline = time.monotonic() + self.args.timeout
        while TELEMETRY - observed.keys():
            remaining = max(0, deadline - time.monotonic())
            msg = self.receive(TELEMETRY - observed.keys(), remaining)
            observed[msg.get_type()] = msg
        attitude = observed["ATTITUDE"]
        for field in ("roll", "pitch", "yaw", "rollspeed", "pitchspeed", "yawspeed"):
            check(math.isfinite(getattr(attitude, field)), f"ATTITUDE {field} is non-finite")
        for name in ("GPS_RAW_INT", "GLOBAL_POSITION_INT"):
            gps = observed[name]
            check(-900000000 <= gps.lat <= 900000000, f"{name} latitude out of range")
            check(-1800000000 <= gps.lon <= 1800000000, f"{name} longitude out of range")
        if self.args.require_fix:
            check(observed["GPS_RAW_INT"].fix_type >= 3, "GPS has no 3D fix")
        remaining = observed["SYS_STATUS"].battery_remaining
        check(-1 <= remaining <= 100, f"unexpected battery remaining {remaining}")
        check(observed["HEARTBEAT"].mavlink_version == 3, "wrong HEARTBEAT version field")
        self.log.event(f"[TELEMETRY] target={self.target} mode={observed['HEARTBEAT'].custom_mode}"
                       f" fix={observed['GPS_RAW_INT'].fix_type} battery={remaining}%"
                       f" mission_seq={observed['MISSION_CURRENT'].seq}")

    def command(self, cmd, *params, target=None):
        data = params + (0.0,) * (7 - len(params))
        return self.link.mav.command_long_encode(*(target or self.target), cmd, 0, *data)

    def command_ack(self, cmd):
        return self.receive({"COMMAND_ACK"}, addressed=True, predicate=lambda msg: msg.command == cmd)

    def command_cases(self):
        unknown = 65535
        for name, command, params, result in (
            ("unknown command", unknown, (), self.m.MAV_RESULT_UNSUPPORTED),
            ("negative arm value", self.m.MAV_CMD_COMPONENT_ARM_DISARM, (-1,), self.m.MAV_RESULT_DENIED),
            ("fractional arm value", self.m.MAV_CMD_COMPONENT_ARM_DISARM, (0.5,), self.m.MAV_RESULT_DENIED),
            ("out-of-range arm value", self.m.MAV_CMD_COMPONENT_ARM_DISARM, (2,), self.m.MAV_RESULT_DENIED),
            ("NaN arm value", self.m.MAV_CMD_COMPONENT_ARM_DISARM, (math.nan,), self.m.MAV_RESULT_DENIED),
            ("infinite arm value", self.m.MAV_CMD_COMPONENT_ARM_DISARM, (math.inf,), self.m.MAV_RESULT_DENIED),
            ("invalid custom mode", self.m.MAV_CMD_DO_SET_MODE, (1, 65535), self.m.MAV_RESULT_DENIED),
            ("non-selectable custom mode", self.m.MAV_CMD_DO_SET_MODE, (1, 7), self.m.MAV_RESULT_DENIED),
            ("missing custom-mode bit", self.m.MAV_CMD_DO_SET_MODE, (0, 1), self.m.MAV_RESULT_DENIED),
        ):
            def validate():
                self.link.mav.send(self.command(command, *params))
                ack = self.command_ack(command)
                check(ack.result == result, f"result {ack.result}, expected {result}")
            self.run(name, validate)

    def gcs_discovery(self):
        cmd = self.m.MAV_CMD_REQUEST_MESSAGE
        self.link.mav.send(self.command(cmd, self.m.MAVLINK_MSG_ID_AUTOPILOT_VERSION))
        seen = set()
        deadline = time.monotonic() + self.args.timeout
        while len(seen) < 2:
            msg = self.receive({"AUTOPILOT_VERSION", "COMMAND_ACK"}, max(0, deadline - time.monotonic()),
                               predicate=lambda entry: entry.get_type() != "COMMAND_ACK" or (
                                   entry.command == cmd and entry.target_system == self.args.source_system
                                   and entry.target_component == self.args.source_component))
            seen.add(msg.get_type())
            if msg.get_type() == "COMMAND_ACK":
                check(msg.result == self.m.MAV_RESULT_ACCEPTED, f"version request returned {msg.result}")
            else:
                check(msg.capabilities & self.m.MAV_PROTOCOL_CAPABILITY_MAVLINK2, "MAVLink 2 capability missing")
                check(msg.capabilities & self.m.MAV_PROTOCOL_CAPABILITY_MISSION_INT, "MISSION_INT capability missing")

    def unknown_command(self):
        self.link.mav.send(self.command(65535))
        check(self.command_ack(65535).result == self.m.MAV_RESULT_UNSUPPORTED,
              "reserved command was not reported as unsupported")

    def bad_crc(self):
        unknown = 65535
        message = self.command(unknown)
        raw = bytearray(message.pack(self.link.mav))
        raw[-1] ^= 1
        self.link.write(bytes(raw))
        try:
            self.receive({"COMMAND_ACK"}, self.args.quiet_window, addressed=True,
                         predicate=lambda msg: msg.command == unknown)
        except TimeoutError:
            pass
        else:
            raise CheckError("bad CRC reached the command handler")
        self.link.mav.send(message)
        check(self.command_ack(unknown).result == self.m.MAV_RESULT_UNSUPPORTED,
              "parser failed to recover after the corrupt frame")

    def wrong_target(self):
        unknown = 65535
        wrong_system = self.target[0] % 255 + 1
        self.link.mav.send(self.command(unknown, target=(wrong_system, self.target[1])))
        try:
            self.receive({"COMMAND_ACK"}, self.args.quiet_window, addressed=True,
                         predicate=lambda msg: msg.command == unknown)
        except TimeoutError:
            return
        raise CheckError("wrong-target command was acknowledged")

    def split_frame(self):
        unknown = 65535
        raw = self.command(unknown).pack(self.link.mav)
        self.link.write(raw[:7])
        try:
            self.receive({"COMMAND_ACK"}, min(0.05, self.args.quiet_window), addressed=True,
                         predicate=lambda msg: msg.command == unknown, heartbeat=False)
        except TimeoutError:
            pass
        else:
            raise CheckError("incomplete frame reached the command handler")
        self.link.write(raw[7:])
        check(self.command_ack(unknown).result == self.m.MAV_RESULT_UNSUPPORTED,
              "split command was not reassembled")

    def mission_response(self, *kinds, timeout=None):
        return self.receive(set(kinds), timeout, addressed=True,
                            predicate=lambda msg: msg.mission_type == self.m.MAV_MISSION_TYPE_MISSION)

    def ack(self, msg, expected):
        check(msg.get_type() == "MISSION_ACK" and msg.type == expected,
              f"expected MISSION_ACK {expected}, got {msg}")

    def request(self, seq, timeout=None):
        msg = self.mission_response("MISSION_REQUEST_INT", "MISSION_ACK", timeout=timeout)
        check(msg.get_type() == "MISSION_REQUEST_INT" and msg.seq == seq,
              f"expected MISSION_REQUEST_INT {seq}, got {msg}")

    def count(self, count):
        self.link.mav.mission_count_send(*self.target, count, self.m.MAV_MISSION_TYPE_MISSION)

    def send_item(self, seq, item):
        self.link.mav.mission_item_int_send(*self.target, seq, item.frame, item.command,
                                          item.current, item.autocontinue, *item.params,
                                          item.x, item.y, item.z, self.m.MAV_MISSION_TYPE_MISSION)

    def upload(self, items):
        self.count(len(items))
        for seq, item in enumerate(items):
            self.request(seq)
            self.send_item(seq, item)
        self.ack(self.mission_response("MISSION_ACK"), self.m.MAV_MISSION_ACCEPTED)

    def download(self, repeat_first=False):
        self.link.mav.mission_request_list_send(*self.target, self.m.MAV_MISSION_TYPE_MISSION)
        count = self.mission_response("MISSION_COUNT").count
        check(count <= self.args.capacity, f"download count {count} exceeds configured capacity")
        items = []
        for seq in range(count):
            self.link.mav.mission_request_int_send(*self.target, seq, self.m.MAV_MISSION_TYPE_MISSION)
            msg = self.mission_response("MISSION_ITEM_INT", "MISSION_ACK")
            check(msg.get_type() == "MISSION_ITEM_INT" and msg.seq == seq, f"download expected item {seq}, got {msg}")
            items.append(Item.from_message(msg))
            if repeat_first and seq == 0:
                self.link.mav.mission_request_int_send(*self.target, seq, self.m.MAV_MISSION_TYPE_MISSION)
                repeat = self.mission_response("MISSION_ITEM_INT", "MISSION_ACK")
                check(repeat.get_type() == "MISSION_ITEM_INT" and repeat.seq == seq,
                      f"repeated download request expected item {seq}, got {repeat}")
                self.compare([Item.from_message(repeat)], [items[-1]])
        if count:
            self.link.mav.mission_ack_send(*self.target, self.m.MAV_MISSION_ACCEPTED, self.m.MAV_MISSION_TYPE_MISSION)
        return items

    def compare(self, actual, expected):
        check(len(actual) == len(expected), f"expected {len(expected)} waypoints, got {len(actual)}")
        for seq, (got, want) in enumerate(zip(actual, expected)):
            same_frame = got.frame == want.frame or {got.frame, want.frame} == {
                self.m.MAV_FRAME_GLOBAL, self.m.MAV_FRAME_GLOBAL_INT}
            check(same_frame and (got.command, got.x, got.y) == (want.command, want.x, want.y)
                  and math.isclose(got.z, want.z, abs_tol=0.011), f"item {seq} differs: {got} vs {want}")

    def mission_cases(self):
        before = self.download()
        check(not before, "use a disposable target with an empty mission before enabling writes")
        armed = self.last_heartbeat.base_mode & self.m.MAV_MODE_FLAG_SAFETY_ARMED
        check(not armed, "mission test target is armed")
        fixture = [Item(self.m.MAV_FRAME_GLOBAL_INT, self.m.MAV_CMD_NAV_WAYPOINT,
                        -1000000 + i * 101, 2000000 + i * 103, 30.25 + i)
                   for i in range(self.args.capacity)]

        def round_trip(items):
            self.upload(items)
            self.compare(self.download(repeat_first=True), items)

        def bad_count():
            self.count(self.args.capacity + 1)
            self.ack(self.mission_response("MISSION_ACK"), self.m.MAV_MISSION_NO_SPACE)
            self.compare(self.download(), fixture[:5])

        def bad_item(item, result):
            self.count(2)
            self.request(0)
            self.send_item(0, fixture[0])
            self.request(1)
            self.send_item(1, item)
            self.ack(self.mission_response("MISSION_ACK"), result)
            self.compare(self.download(), fixture[:5])

        def reordered():
            self.count(5)
            self.request(0)
            self.send_item(1, fixture[1])
            self.request(0)
            self.send_item(0, fixture[0])
            self.request(1)
            self.send_item(0, replace(fixture[0], x=10))
            self.request(1)
            for seq in range(1, 5):
                self.send_item(seq, fixture[seq])
                if seq < 4:
                    self.request(seq + 1)
            self.ack(self.mission_response("MISSION_ACK"), self.m.MAV_MISSION_ACCEPTED)
            self.compare(self.download(), fixture[:5])

        def timeout():
            self.count(2)
            self.request(0)
            self.send_item(0, fixture[0])
            self.request(1)
            deadline = time.monotonic() + self.args.retry_timeout
            retries = 0
            while True:
                msg = self.mission_response("MISSION_REQUEST_INT", "MISSION_ACK",
                                            timeout=max(0, deadline - time.monotonic()))
                if msg.get_type() == "MISSION_ACK":
                    self.ack(msg, self.m.MAV_MISSION_OPERATION_CANCELLED)
                    break
                check(msg.seq == 1, f"retry requested unexpected sequence {msg.seq}")
                retries += 1
            check(retries > 0, "transfer cancelled without retrying")
            self.compare(self.download(), fixture[:5])

        try:
            if not self.run("five-waypoint upload and download", lambda: round_trip(fixture[:5])):
                return
            self.run("capacity plus one", bad_count)
            for name, item, result in (
                ("latitude overflow", replace(fixture[1], x=900000001), self.m.MAV_MISSION_INVALID_PARAM5_X),
                ("latitude underflow", replace(fixture[1], x=-900000001), self.m.MAV_MISSION_INVALID_PARAM5_X),
                ("longitude overflow", replace(fixture[1], y=-1800000001), self.m.MAV_MISSION_INVALID_PARAM6_Y),
                ("positive longitude overflow", replace(fixture[1], y=1800000001), self.m.MAV_MISSION_INVALID_PARAM6_Y),
                ("non-finite altitude", replace(fixture[1], z=math.nan), self.m.MAV_MISSION_INVALID_PARAM7),
                ("infinite altitude", replace(fixture[1], z=math.inf), self.m.MAV_MISSION_INVALID_PARAM7),
                ("unsupported mission command", replace(fixture[1], command=65535), self.m.MAV_MISSION_UNSUPPORTED),
                ("unsupported frame", replace(fixture[1], frame=self.m.MAV_FRAME_LOCAL_NED),
                 self.m.MAV_MISSION_UNSUPPORTED_FRAME),
            ):
                # Refresh the known committed plan even if the previous case exposed data loss.
                if not self.run(f"seed before {name}", lambda: round_trip(fixture[:5])):
                    return
                self.run(name, lambda: bad_item(item, result))
            if not self.run("seed before retry test", lambda: round_trip(fixture[:5])):
                return
            self.run("retry, cancel and retain committed mission", timeout)
            self.run("out-of-order and duplicate item recovery", reordered)
            self.run("exact-capacity round trip", lambda: round_trip(fixture))
        finally:
            self.run("clear disposable mission and verify empty", lambda: round_trip([]))

    def log_list(self):
        self.link.mav.log_request_list_send(*self.target, 0, 0xFFFF)
        entries = {}
        expected_total = None
        deadline = time.monotonic() + self.args.timeout
        while time.monotonic() < deadline:
            msg = self.receive({"LOG_ENTRY"}, max(0.01, deadline - time.monotonic()))
            if msg.num_logs == 0:
                return []
            if expected_total is None:
                expected_total = msg.num_logs
            else:
                check(msg.num_logs == expected_total,
                      f"inconsistent LOG_ENTRY num_logs {msg.num_logs} vs {expected_total}")
            if msg.id in entries:
                prev = entries[msg.id]
                check(prev.size == msg.size and prev.last_log_num == msg.last_log_num,
                      f"conflicting duplicate LOG_ENTRY for log {msg.id}")
            entries[msg.id] = msg
            if len(entries) >= expected_total:
                return [entries[log_id] for log_id in sorted(entries)]
        raise TimeoutError(f"waiting for LOG_ENTRY ({len(entries)}/{expected_total or '?'} received)")

    def _next_missing_span(self, mask):
        try:
            start = mask.index(0)
        except ValueError:
            return None
        end = start + 1
        while end < len(mask) and mask[end] == 0:
            end += 1
        return start, end - start

    def log_download(self, log_id, expected_size=None, retry_budget=3):
        if expected_size is None:
            entries = {entry.id: entry for entry in self.log_list()}
            check(log_id in entries, f"log id {log_id} not present on target")
            expected_size = entries[log_id].size
        check(expected_size >= 0, f"invalid log size {expected_size}")

        buffer = bytearray(expected_size)
        mask = bytearray(expected_size)
        retries_used = 0
        self.link.mav.log_request_data_send(*self.target, log_id, 0,
                                            expected_size if expected_size > 0 else 1)

        try:
            deadline = time.monotonic() + self.args.retry_timeout
            while time.monotonic() < deadline:
                wait_timeout = min(self.args.quiet_window, max(0.01, deadline - time.monotonic()))
                try:
                    msg = self.receive({"LOG_DATA"}, wait_timeout, predicate=lambda entry: entry.id == log_id)
                except TimeoutError:
                    span = self._next_missing_span(mask)
                    if span is None:
                        break
                    check(retries_used < retry_budget,
                          f"missing log slice at offset {span[0]}..{span[0] + span[1]} after {retries_used} retry(s)")
                    retries_used += 1
                    self.link.mav.log_request_data_send(*self.target, log_id, span[0], span[1])
                    continue

                check(msg.count <= 90, f"LOG_DATA count {msg.count} exceeds 90-byte MAVLink limit")
                if msg.count == 0:
                    if expected_size == 0:
                        return b""
                    span = self._next_missing_span(mask)
                    if span is None:
                        return bytes(buffer)
                    check(retries_used < retry_budget,
                          f"EOF received with missing bytes at offset {span[0]}..{span[0] + span[1]}")
                    retries_used += 1
                    self.link.mav.log_request_data_send(*self.target, log_id, span[0], span[1])
                    continue

                check(msg.ofs + msg.count <= expected_size,
                      f"LOG_DATA slice [{msg.ofs}..{msg.ofs + msg.count}) exceeds expected size {expected_size}")
                chunk = bytes(msg.data[:msg.count])
                for index, byte in enumerate(chunk):
                    pos = msg.ofs + index
                    if mask[pos]:
                        check(buffer[pos] == byte,
                              f"conflicting duplicate LOG_DATA byte at offset {pos}")
                    buffer[pos] = byte
                    mask[pos] = 1

                span = self._next_missing_span(mask)
                if span is None:
                    return bytes(buffer)
                if msg.count < 90 and (msg.ofs + msg.count) < expected_size:
                    check(retries_used < retry_budget,
                          f"truncated LOG_DATA chunk ({msg.count}B at {msg.ofs}) for log {log_id}")
                    retries_used += 1
                    self.link.mav.log_request_data_send(*self.target, log_id, span[0], span[1])

            span = self._next_missing_span(mask)
            check(span is None,
                  f"log {log_id} download incomplete before timeout (first gap at {span[0] if span else expected_size})")
            return bytes(buffer)
        finally:
            self.link.mav.log_request_end_send(*self.target)

    def log_erase(self):
        self.link.mav.log_erase_send(*self.target)
        deadline = time.monotonic() + self.args.retry_timeout
        while time.monotonic() < deadline:
            time.sleep(min(self.args.quiet_window, max(0.01, deadline - time.monotonic())))
            if not self.log_list():
                return
        raise CheckError("LOG_ERASE did not clear target logs")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("endpoint", nargs="?", default=DEFAULT_ENDPOINT,
                        help="proxy ws:// URL, host serial port, or pymavlink UDP/TCP endpoint (default: %(default)s)")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD,
                        help="direct serial baud (default: %(default)s); set the proxy's baud separately")
    parser.add_argument("--timeout", type=float, default=5)
    parser.add_argument("--quiet-window", type=float, default=0.75)
    parser.add_argument("--retry-timeout", type=float, default=20)
    parser.add_argument("--source-system", type=int, default=255)
    parser.add_argument("--source-component", type=int, default=190)
    parser.add_argument("--target-system", type=int)
    parser.add_argument("--target-component", type=int, default=1)
    parser.add_argument("--capacity", type=int, choices=range(5, 11), default=5)
    parser.add_argument("--require-fix", action="store_true")
    parser.add_argument("--mission-write", action="store_true",
                        help="run upload/negative/clear cases on a disposable target with an empty mission")
    parser.add_argument("--command-validation", action="store_true",
                        help="send invalid arm and mode requests on SITL or a bench with motor power isolated")
    parser.add_argument("--gcs-discovery", action="store_true",
                        help="request AUTOPILOT_VERSION and check the MAVLink 2 and MISSION_INT capability bits")
    parser.add_argument("--transport-only", action="store_true",
                        help="verify MAVLink 2 transport bring-up and skip mission protocol checks")
    parser.add_argument("--log-only", action="store_true",
                        help="connect for HEARTBEAT and run only the requested --log-* SPI3 operations")
    parser.add_argument("--log-list", action="store_true",
                        help="list onboard SPI3 logs via LOG_REQUEST_LIST")
    parser.add_argument("--log-download", type=int, metavar="ID",
                        help="download onboard SPI3 log ID via LOG_REQUEST_DATA")
    parser.add_argument("--log-out", type=Path,
                        help="write downloaded SPI3 log bytes to this file")
    parser.add_argument("--log-erase", action="store_true",
                        help="erase onboard SPI3 logs via LOG_ERASE (disarmed only)")
    args = parser.parse_args()
    if args.transport_only and args.mission_write:
        parser.error("--transport-only cannot be combined with --mission-write")
    if args.log_out is not None and args.log_download is None:
        parser.error("--log-out requires --log-download")
    if args.log_only and not (args.log_list or args.log_download is not None or args.log_erase):
        parser.error("--log-only requires at least one of --log-list, --log-download, or --log-erase")
    if min(args.baud, args.timeout, args.quiet_window, args.retry_timeout) <= 0:
        parser.error("baud and timeouts must be positive")
    for ident in (args.source_system, args.source_component, args.target_system, args.target_component):
        if ident is not None and not 1 <= ident <= 255:
            parser.error("system and component IDs must be in 1..255")

    try:
        with SessionLog() as log:
            return run_session(args, log)
    except OSError as error:
        print(f"ERROR opening or writing the session log: {error}", file=sys.stderr)
        return 1


def run_session(args, log):
    use_proxy = args.endpoint.lower().startswith(("ws://", "wss://"))
    log.event(f"[SESSION] endpoint={args.endpoint} timeout={args.timeout:g}s "
              f"source={args.source_system}:{args.source_component} "
              f"target={args.target_system or 'auto'}:{args.target_component}")
    log.event(f"[LOG] {log.path}")
    log.event("[TRANSPORT] Serial baud is set by the proxy" if use_proxy
              else f"[TRANSPORT] Direct serial baud setting {args.baud}")
    os.environ["MAVLINK20"] = "1"
    try:
        from pymavlink import mavutil
    except ImportError as error:
        log.event(f"[ERROR] {error}. Install pymavlink and pyserial on the host.")
        return 2
    link = None
    try:
        if use_proxy:
            link = ProxyWebSocket(args.endpoint, mavutil.mavlink, args, log)
        else:
            link = mavutil.mavlink_connection(args.endpoint, baud=args.baud, dialect="common",
                                             source_system=args.source_system, source_component=args.source_component,
                                             robust_parsing=True)
        log.trace_transport(link, raw_rx=not use_proxy)
        log.event("[CONNECTED] Waiting for an autopilot MAVLink HEARTBEAT")
        suite = Suite(link, mavutil.mavlink, args, log)
        suite.receive({"HEARTBEAT"})
        if not args.log_only:
            suite.run("MAVLink 2 telemetry", suite.telemetry)
            if args.command_validation:
                suite.command_cases()
            else:
                suite.run("unsupported command acknowledgement", suite.unknown_command)
            if args.gcs_discovery:
                suite.run("GCS discovery capabilities", suite.gcs_discovery)
            suite.run("wrong-system routing", suite.wrong_target)
            suite.run("bad CRC rejection and recovery", suite.bad_crc)
            # Serial and TCP are byte streams. UDP peers may require a complete frame per datagram.
            if not args.endpoint.startswith(("udp:", "udpin:", "udpout:", "udpbcast:")):
                suite.run("split command frame", suite.split_frame)
            if args.transport_only:
                log.event("[SKIP] mission protocol checks skipped (--transport-only)")
            elif args.mission_write:
                suite.run("disposable mission preconditions", suite.mission_cases)
            else:
                suite.run("read-only mission download", suite.download)
        if args.log_list:
            def check_list():
                entries = suite.log_list()
                suite.log.event(f"[LOG LIST] count={len(entries)} " +
                                ", ".join(f"id={entry.id}:{entry.size}B" for entry in entries))
            suite.run("SPI3 log list", check_list)
        if args.log_download is not None:
            def check_download():
                data = suite.log_download(args.log_download)
                if args.log_out is not None:
                    args.log_out.write_bytes(data)
                summary = f"{len(data)}B"
                if len(data) >= ARIES_LOG_RECORD_STRUCT.size and len(data) % ARIES_LOG_RECORD_STRUCT.size == 0:
                    records = decode_aries_log_records(data)
                    summary = f"{len(data)}B ({len(records)} sample record(s))"
                suite.log.event(f"[LOG DOWNLOAD] id={args.log_download} {summary}")
            suite.run(f"SPI3 log {args.log_download} download", check_download)
        if args.log_erase:
            suite.run("SPI3 log erase", suite.log_erase)
        log.event(f"[RESULT] {suite.failures} failed check(s), {suite.bad_frames} unparsed inbound chunk(s)")
        return int(suite.failures != 0)
    except (OSError, TimeoutError, CheckError) as error:
        log.event(f"[ERROR] {error}")
        return 1
    finally:
        try:
            if link is not None:
                link.close()
        finally:
            log.event(f"[SESSION END] TX attempted {log.tx_bytes} bytes, RX observed {log.rx_bytes} bytes")


if __name__ == "__main__":
    sys.exit(main())
