"""Phase 8 regression tests for the USB bench profiles and MAVLink client.

The wire cases model the observed Phase 8 trace without opening sockets or
serial ports. Tests that specify improved startup diagnostics are test-first.
"""

import importlib.util
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "scripts" / "phase8_mavlink_test.py"
SPEC = importlib.util.spec_from_file_location("phase8_mavlink_test", SCRIPT)
harness = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = harness
SPEC.loader.exec_module(harness)


class BenchProfileTest(unittest.TestCase):
    def profile(self, name=None):
        # Exercise the target's configuration ordering with the host preprocessor.
        command = shlex.split(os.environ.get("CC", "cc")) + [
            "-E", "-dM", "-x", "c",
            "-I", str(ROOT / "src/main"),
            "-I", str(ROOT / "src/platform/ARIES/target/ARIESV3"),
            "-D", "USE_CONFIG",
            "-D", "TARGET_FLASH_SIZE=256",
        ]
        if name is not None:
            command.extend(("-D", f"ARIES_FLIGHT_MODE_{name}"))
        command.append("-")
        source = ('#include "config.h"\n#include "target/common_pre.h"\n'
                  '#include "target.h"\n')
        result = subprocess.run(command, input=source, text=True, capture_output=True, check=True)
        return dict(re.findall(r"^#define (\w+)(?: ([^\n]*))?$", result.stdout, re.MULTILINE))

    def test_mavlink_only_selects_usb_telemetry_without_competing_msp_or_cli(self):
        profile = self.profile("MAVLINK_ONLY")
        self.assertIn("USE_TELEMETRY_MAVLINK", profile)
        self.assertIn("FEATURE_TELEMETRY", profile["DEFAULT_FEATURES"])
        self.assertEqual(profile["MAVLINK_TELEMETRY_UART"], "SERIAL_PORT_UART0")
        self.assertEqual(profile["MAVLINK_TELEMETRY_BAUD"], "BAUD_115200")
        self.assertNotIn("MSP_UART", profile)
        self.assertNotIn("USE_MSP", profile)
        self.assertNotIn("USE_CLI", profile)

    def test_other_profiles_keep_msp_without_inheriting_temporary_mavlink_route(self):
        for name in ("BENCH", "LEAN_MSP"):
            with self.subTest(profile=name):
                profile = self.profile(name)
                self.assertIn("USE_MSP", profile)
                self.assertEqual(profile["MSP_UART"], "SERIAL_PORT_UART0")
                self.assertNotIn("MAVLINK_TELEMETRY_UART", profile)
                self.assertEqual("USE_CLI" in profile, name == "BENCH")

    def test_unspecified_profile_does_not_silently_take_over_usb_with_mavlink(self):
        profile = self.profile()
        self.assertIn("USE_MSP", profile)
        self.assertIn("USE_CLI", profile)
        self.assertEqual(profile["MSP_UART"], "SERIAL_PORT_UART0")
        self.assertNotIn("MAVLINK_TELEMETRY_UART", profile)


def heartbeat(system=1, component=1, kind=2, start=0xFD):
    return SimpleNamespace(
        type=kind,
        get_type=lambda: "HEARTBEAT",
        get_srcSystem=lambda: system,
        get_srcComponent=lambda: component,
        get_msgbuf=lambda: bytes([start]),
    )


class StartupTest(unittest.TestCase):
    def setUp(self):
        self.clock = 0.0
        self.log = Mock(tx_bytes=0, rx_bytes=0)
        self.link = Mock()
        self.args = SimpleNamespace(timeout=1.25, source_system=255, source_component=190,
                                    target_system=1, target_component=1)
        protocol = SimpleNamespace(MAV_TYPE_GCS=6, MAV_AUTOPILOT_INVALID=8)
        self.suite = harness.Suite(self.link, protocol, self.args, self.log)
        clock = patch.object(harness.time, "monotonic", side_effect=lambda: self.clock)
        clock.start()
        self.addCleanup(clock.stop)

    def replay(self, *records):
        pending = iter(records)

        def receive(*, blocking, timeout):
            self.assertTrue(blocking)
            record = next(pending, None)
            if isinstance(record, bytes):
                self.log.rx_bytes += len(record)
                return SimpleNamespace(get_type=lambda: "BAD_DATA", data=record)
            if record is None:
                self.clock += timeout
            return record

        self.link.recv_match.side_effect = receive

    def test_gcs_echo_and_other_autopilot_ids_do_not_hide_requested_heartbeat(self):
        wanted = heartbeat()
        self.replay(heartbeat(255, 190, kind=6), heartbeat(2), heartbeat(1, 42), wanted)
        self.assertIs(self.suite.receive({"HEARTBEAT"}), wanted)
        self.assertEqual(self.suite.target, (1, 1))

    def test_startup_ignores_other_protocol_bytes_if_a_mavlink_heartbeat_arrives(self):
        wanted = heartbeat()
        self.replay(b"\x02\x03", b"[HBHEX 123,4,0022FD50,0,0,2,0,0,1]\r\n", wanted)
        self.assertIs(self.suite.receive({"HEARTBEAT"}), wanted)

    def test_mavlink_v1_heartbeat_reports_protocol_version_mismatch(self):
        self.replay(heartbeat(start=0xFE))
        with self.assertRaisesRegex(harness.CheckError, "was not MAVLink 2"):
            self.suite.receive({"HEARTBEAT"})

    def test_silent_link_timeout_reports_no_serial_bytes(self):
        self.replay()
        with self.assertRaisesRegex(TimeoutError, r"(?is)HEARTBEAT.*(?:no .*bytes|0 .*bytes)"):
            self.suite.receive({"HEARTBEAT"})
        self.assertIsNone(self.suite.target)

    def test_heartbeat_timeout_with_bench_trace_reports_observed_diagnostics(self):
        # Script sessions observed CLI markers and a probe heartbeat, not an MSP
        # packet. These bytes are evidence of a live board, not proof of MSP.
        self.replay(b"\x02\x03", b"[HBHEX 413181,3719,0022FD50,0,0,2,0,0,1]\r\n")
        with self.assertRaisesRegex(TimeoutError, r"(?is)HEARTBEAT.*(?:HBHEX|diagnostic)"):
            self.suite.receive({"HEARTBEAT"})
        self.assertIsNone(self.suite.target)

    def test_heartbeat_timeout_with_only_phase9_cli_markers_names_the_observed_bytes(self):
        # Phase 9 received only the CLI delimiters after the third heartbeat.
        for chunks in ((b"\x02\x03",), (b"\x02", b"\x03")):
            with self.subTest(chunks=chunks):
                self.replay(*chunks)
                suite = harness.Suite(self.link, self.suite.m, self.args, self.log)

                with self.assertRaises(TimeoutError) as error:
                    suite.receive({"HEARTBEAT"})

                diagnostic = str(error.exception)
                self.assertRegex(diagnostic, r"(?i)HEARTBEAT.*\bCLI\b")
                self.assertIn("02 03", diagnostic)
                self.assertNotRegex(diagnostic, r"(?i)HBHEX|T2FRZ|valid MSP")
                self.assertIsNone(suite.target)

    def test_heartbeat_timeout_with_valid_msp_reply_reports_wrong_wire_protocol(self):
        # MSP_API_VERSION reply from phase8.log, including the valid XOR byte.
        self.replay(bytes.fromhex("24 4D 3E 03 01 00 01 31 32"))
        with self.assertRaisesRegex(TimeoutError, r"(?is)HEARTBEAT.*MSP"):
            self.suite.receive({"HEARTBEAT"})
        self.assertIsNone(self.suite.target)

    def test_split_msp_reply_is_recognized_without_a_websocket_frame_boundary_assumption(self):
        self.replay(b"$", b"M>\x03\x01", b"\x00\x01\x31\x32")
        with self.assertRaisesRegex(TimeoutError, r"(?is)HEARTBEAT.*MSP"):
            self.suite.receive({"HEARTBEAT"})
        self.assertIsNone(self.suite.target)

    def test_bad_msp_checksum_does_not_report_a_confirmed_msp_reply(self):
        self.replay(bytes.fromhex("24 4D 3E 03 01 00 01 31 33"))
        with self.assertRaises(TimeoutError) as error:
            self.suite.receive({"HEARTBEAT"})
        self.assertNotRegex(str(error.exception), r"(?i)valid MSP|confirmed MSP")
        self.assertIsNone(self.suite.target)

    def test_wrong_system_and_component_are_reported_when_link_is_carrying_mavlink(self):
        self.replay(heartbeat(system=2), heartbeat(system=1, component=42))
        with self.assertRaises(TimeoutError) as error:
            self.suite.receive({"HEARTBEAT"})
        self.assertIn("2:1", str(error.exception))
        self.assertIn("1:42", str(error.exception))
        self.assertIsNone(self.suite.target)

    def test_selected_autopilot_is_not_replaced_by_a_later_heartbeat(self):
        wanted = heartbeat()
        self.replay(wanted)
        self.suite.receive({"HEARTBEAT"})
        next_wanted = heartbeat()
        self.replay(heartbeat(system=2), heartbeat(component=42), next_wanted)
        self.assertIs(self.suite.receive({"HEARTBEAT"}), next_wanted)
        self.assertEqual(self.suite.target, (1, 1))


class ProxyTransportTest(unittest.TestCase):
    class SocketError(Exception):
        pass

    class SocketTimeout(SocketError):
        pass

    def setUp(self):
        self.socket = Mock()
        self.parser = Mock()
        self.log = Mock()
        self.args = SimpleNamespace(timeout=1.25, source_system=255, source_component=190)
        self.endpoint = "ws://127.0.0.1:5761"
        self.websocket = SimpleNamespace(
            WebSocketException=self.SocketError,
            WebSocketTimeoutException=self.SocketTimeout,
            create_connection=Mock(return_value=self.socket),
        )
        self.protocol = SimpleNamespace(MAVLink=Mock(return_value=self.parser))
        modules = patch.dict(sys.modules, {"websocket": self.websocket})
        modules.start()
        self.addCleanup(modules.stop)

    def connect(self):
        return harness.ProxyWebSocket(self.endpoint, self.protocol, self.args, self.log)

    def test_open_requests_binary_subprotocol_and_preserves_tx_bytes(self):
        link = self.connect()
        self.websocket.create_connection.assert_called_once_with(
            self.endpoint, timeout=self.args.timeout, subprotocols=["binary"])
        self.protocol.MAVLink.assert_called_once_with(link, srcSystem=255, srcComponent=190)
        self.assertTrue(self.parser.robust_parsing)
        link.write(bytearray(b"\xfd\x00\xff"))
        self.socket.send_binary.assert_called_once_with(b"\xfd\x00\xff")
        link.close()
        self.socket.close.assert_called_once_with()

    def test_network_rejection_is_distinct_from_heartbeat_timeout(self):
        self.websocket.create_connection.side_effect = self.SocketError("HTTP upgrade rejected")
        with self.assertRaisesRegex(harness.CheckError, "WebSocket connection.*upgrade rejected"):
            self.connect()

    def test_rx_timeout_returns_no_frame_while_eof_and_websocket_text_are_errors(self):
        link = self.connect()
        self.parser.parse_char.return_value = None
        self.socket.recv.side_effect = [self.SocketTimeout(), "", "not binary"]
        self.assertIsNone(link.recv_match(blocking=True, timeout=0.2))
        with self.assertRaisesRegex(harness.CheckError, "WebSocket closed"):
            link.recv_match(blocking=True, timeout=0.2)
        with self.assertRaisesRegex(harness.CheckError, "text message"):
            link.recv_match(blocking=True, timeout=0.2)
        self.log.traffic.assert_not_called()

    def test_fragmented_rx_and_buffered_second_frame_survive_one_proxy_read(self):
        link = self.connect()
        first_fragment = b"\xfd\x09"
        second_fragment = b"first-frame-suffix-and-another-frame"
        first, second = heartbeat(), heartbeat(component=42)
        self.socket.recv.side_effect = [first_fragment, second_fragment]
        # Simulate pymavlink withholding a partial frame, then buffering the
        # second decoded message from a coalesced payload until asked for it.
        self.parser.parse_char.side_effect = [None, None, None, first, second]
        self.assertIs(link.recv_match(blocking=True, timeout=0.2), first)
        self.assertIs(link.recv_match(blocking=True, timeout=0.2), second)
        self.assertEqual(self.socket.recv.call_count, 2)
        self.assertEqual(self.parser.parse_char.call_args_list,
                         [unittest.mock.call(data) for data in
                          (b"", first_fragment, b"", second_fragment, b"")])
        self.assertEqual(self.log.traffic.call_args_list,
                         [unittest.mock.call("RX", data) for data in (first_fragment, second_fragment)])


class SessionLogTest(unittest.TestCase):
    def test_connection_timeout_log_preserves_wire_bytes_and_byte_counters(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(
                harness, "Path", side_effect=lambda name: Path(directory) / name):
            with harness.SessionLog() as log:
                write = Mock()
                port = SimpleNamespace(write=write, recv=Mock(return_value=b"\x02\x03"))
                log.trace_transport(port, raw_rx=True)
                packet = bytes.fromhex("FD 09 00 00 02 FF BE 00 00 00 00 00 00 00 06 08 00 00 03 6D 3F")
                port.write(packet)
                write.assert_called_once_with(packet)
                self.assertEqual(port.recv(2), b"\x02\x03")
                log.event("[ERROR] waiting for HEARTBEAT", echo=False)
                self.assertEqual((log.tx_bytes, log.rx_bytes), (21, 2))

            captured = log.path.read_text(encoding="utf-8")
            self.assertEqual(log.path.parent.name, "pymavlink_logs")
            self.assertRegex(log.path.name, r"^pymavlink_log_\d{8}_\d{6}_\d{6}\.log$")
            self.assertIn("[TX 21B]", captured)
            self.assertIn("[RX 2B]\n  HEX  : 02 03\n  ASCII: \\x02\\x03", captured)
            self.assertIn("[ERROR] waiting for HEARTBEAT", captured)


if __name__ == "__main__":
    unittest.main()
