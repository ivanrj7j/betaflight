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
    def profile(self, name=None, probe=False, m10=False, bench_cli=None):
        # Exercise the target's configuration ordering with the host preprocessor.
        command = shlex.split(os.environ.get("CC", "cc")) + [
            "-E", "-dM", "-x", "c",
            "-I", str(ROOT / "src/main"),
            "-I", str(ROOT / "src/platform/ARIES/target/ARIESV3"),
            "-D", "USE_CONFIG",
            "-D", "TARGET_FLASH_SIZE=256",
            "-D", f"ARIES_PROBE_DEBUG={int(probe)}",
            "-D", "ARIES_DEV_LOGGING=0",
        ]
        if name is not None:
            command.extend(("-D", f"ARIES_FLIGHT_MODE_{name}"))
        if m10:
            command.extend(("-D", "ARIES_M10_GPS_BENCH=1"))
        if bench_cli is not None:
            command.extend(("-D", f"ARIES_BENCH_CLI={int(bench_cli)}"))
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

    def test_configurator_only_option_reaches_target_compiler(self):
        result = subprocess.run(
            ["make", "-n", "-p", "help", "TARGET=ARIESV3", "ARIES_FLIGHT_MODE=BENCH",
             "ARIES_M10_GPS_BENCH=1", "ARIES_BENCH_CLI=0"],
            cwd=ROOT, text=True, capture_output=True, check=True,
        )
        self.assertIsNotNone(
            re.search(r"(?m)^DEVICE_FLAGS\s*:?=.*-DARIES_BENCH_CLI=0(?:\s|$)", result.stdout),
            "Make did not pass ARIES_BENCH_CLI=0 to the firmware compiler",
        )

    def test_configurator_only_keeps_full_msp_and_m10_drivers(self):
        full = self.profile("BENCH", m10=True)
        cli_free = self.profile("BENCH", m10=True, bench_cli=False)

        self.assertIn("USE_CLI", full)
        self.assertFalse("USE_CLI" in cli_free, "Configurator-only build still defines USE_CLI")
        self.assertIn("USE_MSP", cli_free)
        self.assertNotIn("USE_MSP_LEAN", cli_free)
        for setting in ("MSP_UART", "GPS_UART", "SERIALRX_UART", "DEFAULT_FEATURES"):
            with self.subTest(setting=setting):
                self.assertEqual(cli_free[setting], full[setting])
        for driver in ("USE_GPS_UBLOX", "USE_MAG_IST8310", "USE_SERIALRX_CRSF",
                       "USE_GYRO_SPI_ICM42688P", "USE_BARO_BMP388", "USE_ADC", "USE_MOTOR"):
            with self.subTest(driver=driver):
                self.assertIn(driver, cli_free)

    def test_m10_mavlink_combination_is_accepted_by_the_target_build(self):
        # Exercise Make's actual option validation before invoking any compiler.
        # A rejected pairing prevents every higher-level bench check.
        result = subprocess.run(
            ["make", "-n", "help", "TARGET=ARIESV3",
             "ARIES_FLIGHT_MODE=MAVLINK_ONLY", "ARIES_M10_GPS_BENCH=1"],
            cwd=ROOT, text=True, capture_output=True,
        )
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_m10_mavlink_combination_enables_both_features_and_keeps_existing_devices(self):
        profile = self.profile("MAVLINK_ONLY", m10=True)
        self.assertIn("FEATURE_GPS", profile["DEFAULT_FEATURES"])
        self.assertIn("FEATURE_TELEMETRY", profile["DEFAULT_FEATURES"])
        for setting, expected in (
            ("MAVLINK_TELEMETRY_UART", "SERIAL_PORT_UART0"),
            ("MAVLINK_TELEMETRY_BAUD", "BAUD_115200"),
            ("SERIALRX_UART", "SERIAL_PORT_USART1"),
            ("GPS_UART", "SERIAL_PORT_USART2"),
            ("MAG_I2C_INSTANCE", "I2CDEV_0"),
        ):
            with self.subTest(setting=setting):
                self.assertEqual(profile.get(setting), expected)
        for driver in (
            "USE_TELEMETRY_MAVLINK", "USE_GPS_UBLOX", "USE_SERIALRX_CRSF",
            "USE_MAG_IST8310", "USE_GYRO_SPI_ICM42688P", "USE_ACC_SPI_ICM42688P",
            "USE_BARO_BMP388", "USE_ADC",
        ):
            with self.subTest(driver=driver):
                self.assertIn(driver, profile)
        self.assertNotIn("MSP_UART", profile)

    def test_dual_usb_bench_build_selects_one_firmware_with_both_protocols(self):
        # Exercise the same Make entry point used to produce the flashable image.
        result = subprocess.run(
            ["make", "-n", "-p", "help", "TARGET=ARIESV3",
             "ARIES_FLIGHT_MODE=BENCH_DUAL_USB", "ARIES_M10_GPS_BENCH=1"],
            cwd=ROOT, text=True, capture_output=True, check=False,
        )

        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIsNotNone(re.search(
            r"(?m)^DEVICE_FLAGS\s*:?=.*-DARIES_FLIGHT_MODE_BENCH_DUAL_USB=1(?:\s|$)",
            result.stdout,
        ), "Make did not pass BENCH_DUAL_USB to the compiler")

    def test_dual_usb_bench_retains_full_msp_and_enables_mavlink_on_the_same_uart(self):
        profile = self.profile("BENCH_DUAL_USB", m10=True)

        # The board has one USB UART. Changing just the names of two separate
        # profiles would still make one of the two ground applications time out.
        self.assertIn("USE_MSP", profile)
        self.assertNotIn("USE_MSP_LEAN", profile)
        self.assertTrue("USE_TELEMETRY_MAVLINK" in profile, "Build lacks MAVLink telemetry")
        self.assertIn("FEATURE_GPS", profile["DEFAULT_FEATURES"])
        self.assertIn("FEATURE_TELEMETRY", profile["DEFAULT_FEATURES"])
        self.assertEqual(profile["MSP_UART"], "SERIAL_PORT_UART0")
        self.assertEqual(profile.get("MAVLINK_TELEMETRY_UART"), profile["MSP_UART"])
        self.assertEqual(profile.get("MAVLINK_TELEMETRY_BAUD"), "BAUD_115200")

    def test_dual_usb_bench_leaves_the_existing_devices_on_their_buses(self):
        bench = self.profile("BENCH", m10=True)
        dual = self.profile("BENCH_DUAL_USB", m10=True)

        for setting in ("SERIALRX_UART", "GPS_UART", "MAG_I2C_INSTANCE",
                        "BARO_I2C_INSTANCE", "ADC_VBAT_PIN", "ADC_CURR_PIN",
                        "MOTOR1_PIN", "MOTOR2_PIN", "MOTOR3_PIN", "MOTOR4_PIN"):
            with self.subTest(setting=setting):
                self.assertEqual(dual[setting], bench[setting])
        for driver in ("USE_GPS_UBLOX", "USE_MAG_IST8310", "USE_SERIALRX_CRSF",
                       "USE_GYRO_SPI_ICM42688P", "USE_ACC_SPI_ICM42688P",
                       "USE_BARO_BMP388", "USE_ADC", "USE_MOTOR",
                       "USE_ARIES_SPI3_LOGGER"):
            with self.subTest(driver=driver):
                self.assertIn(driver, dual)

    def test_phase10_thin_probe_keeps_the_selected_uart0_protocol(self):
        for name in ("BENCH", "LEAN_MSP", "MAVLINK_ONLY"):
            with self.subTest(profile=name):
                clean = self.profile(name)
                probe = self.profile(name, probe=True)

                for setting in ("USE_MSP", "USE_CLI", "MSP_UART", "USE_TELEMETRY_MAVLINK",
                                "MAVLINK_TELEMETRY_UART", "MAVLINK_TELEMETRY_BAUD"):
                    self.assertEqual(probe.get(setting), clean.get(setting), setting)
                self.assertIn("USE_ARIES_SPI3_LOGGER", probe)
                self.assertNotIn("USE_IMMEDIATE_CLI", probe)
                if name == "MAVLINK_ONLY":
                    self.assertNotIn("USE_MSP", probe)
                    self.assertEqual(probe.get("MAVLINK_TELEMETRY_UART"), "SERIAL_PORT_UART0")
                else:
                    self.assertIn("USE_MSP", probe)
                    self.assertEqual(probe.get("MSP_UART"), "SERIAL_PORT_UART0")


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


def make_log_entry(log_id, num_logs, last_log_num, size, system=1, component=1):
    return SimpleNamespace(
        id=log_id,
        num_logs=num_logs,
        last_log_num=last_log_num,
        time_utc=0,
        size=size,
        get_type=lambda: "LOG_ENTRY",
        get_srcSystem=lambda: system,
        get_srcComponent=lambda: component,
        get_msgbuf=lambda: b"\xfd",
    )


def make_log_data(log_id, ofs, chunk, system=1, component=1):
    padded = bytes(chunk).ljust(90, b"\x00")
    return SimpleNamespace(
        id=log_id,
        ofs=ofs,
        count=len(chunk),
        data=list(padded),
        get_type=lambda: "LOG_DATA",
        get_srcSystem=lambda: system,
        get_srcComponent=lambda: component,
        get_msgbuf=lambda: b"\xfd",
    )


class LogTransferTest(unittest.TestCase):
    def setUp(self):
        self.clock = 0.0
        self.log = Mock(tx_bytes=0, rx_bytes=0)
        self.mav = Mock()
        self.link = SimpleNamespace(mav=self.mav, recv_match=None)
        self.args = SimpleNamespace(
            timeout=2.0,
            quiet_window=0.25,
            retry_timeout=5.0,
            source_system=255,
            source_component=190,
            target_system=1,
            target_component=1,
        )
        protocol = SimpleNamespace(MAV_TYPE_GCS=6, MAV_AUTOPILOT_INVALID=8)
        self.suite = harness.Suite(self.link, protocol, self.args, self.log)
        self.suite.target = (1, 1)
        clock = patch.object(harness.time, "monotonic", side_effect=self._now)
        clock.start()
        self.addCleanup(clock.stop)

    def _now(self):
        return self.clock

    def _queue_responses(self, script):
        pending = list(script)

        def recv_match(*, blocking, timeout):
            self.assertTrue(blocking)
            if not pending:
                self.clock += max(timeout, 0.01)
                return None
            item = pending.pop(0)
            if item is None:
                self.clock += max(timeout, 0.01)
                return None
            return item

        self.link.recv_match = recv_match

    def test_log_list_handles_empty_volume_and_sorted_entries(self):
        self._queue_responses([make_log_entry(0, 0, 0, 0)])
        self.assertEqual(self.suite.log_list(), [])
        self.mav.log_request_list_send.assert_called_once_with(1, 1, 0, 0xFFFF)

        self.mav.reset_mock()
        self._queue_responses([
            make_log_entry(2, 2, 2, 136),
            make_log_entry(99, 99, 99, 10, system=9),  # wrong peer ignored
            make_log_entry(1, 2, 2, 68),
        ])
        entries = self.suite.log_list()
        self.assertEqual([(e.id, e.size) for e in entries], [(1, 68), (2, 136)])

    def test_log_download_handles_reorder_duplicates_and_dropped_slice_retry(self):
        payload = bytes((i * 37 + 11) & 0xFF for i in range(210))
        self._queue_responses([
            make_log_data(99, 0, b"wrong-log"),        # wrong log id ignored
            make_log_data(1, 180, payload[180:210]),    # tail chunk arrives first (< 90)
            make_log_data(1, 180, payload[180:210]),    # identical duplicate chunk
            make_log_data(1, 0, payload[0:90]),         # head chunk; [90..180) dropped
            None,
            None,                                       # quiet window gap (> 0.25s) triggers slice retry
            make_log_data(1, 90, payload[90:180]),      # sent in response to retry request
        ])
        result = self.suite.log_download(1, expected_size=len(payload), retry_budget=2)
        self.assertEqual(result, payload)
        self.assertEqual(self.mav.log_request_data_send.call_args_list, [
            unittest.mock.call(1, 1, 1, 0, 210),
            unittest.mock.call(1, 1, 1, 90, 90),
        ])
        self.mav.log_request_end_send.assert_called_once_with(1, 1)

    def test_log_download_rejects_conflicting_duplicates_and_permanent_truncation(self):
        payload = bytes(range(120))
        self._queue_responses([
            make_log_data(1, 0, payload[0:90]),
            make_log_data(1, 0, b"\xFF" * 90),
        ])
        with self.assertRaisesRegex(harness.CheckError, "conflicting duplicate"):
            self.suite.log_download(1, expected_size=120)
        self.mav.log_request_end_send.assert_called_once_with(1, 1)

        self.mav.reset_mock()
        self._queue_responses([
            make_log_data(1, 0, payload[0:90]),
            make_log_data(1, 90, b""),
        ])
        with self.assertRaisesRegex(harness.CheckError, "EOF received with missing bytes"):
            self.suite.log_download(1, expected_size=120, retry_budget=0)

    def test_log_download_accepts_zero_length_and_decodes_34_byte_records(self):
        self._queue_responses([make_log_data(3, 0, b"")])
        self.assertEqual(self.suite.log_download(3, expected_size=0), b"")

        raw = harness.ARIES_LOG_RECORD_STRUCT.pack(
            0x52, 1, 0x00FF, 0xFFFFFFFC,
            -451, 220, -1795, 1680, 1450,
            5, 1, -378136000, 144963100, -250, 3, 0,
        )
        records = harness.decode_aries_log_records(raw)
        self.assertEqual(len(records), 1)
        self.assertEqual(records[0].time_us, 0xFFFFFFFC)
        self.assertEqual(records[0].roll_decideg, -451)
        self.assertEqual(records[0].lat_1e7, -378136000)
        self.assertEqual(records[0].alt_cm, -250)
        self.assertEqual(records[0].mission_wp, 3)

        bad_magic = b"\x00" + raw[1:]
        with self.assertRaisesRegex(harness.CheckError, "unexpected record magic"):
            harness.decode_aries_log_records(bad_magic)
        with self.assertRaisesRegex(harness.CheckError, "not a multiple of 34"):
            harness.decode_aries_log_records(raw[:-1])


if __name__ == "__main__":
    unittest.main()
