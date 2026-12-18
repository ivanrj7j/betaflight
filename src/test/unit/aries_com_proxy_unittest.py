#!/usr/bin/env python3
"""
Test Suite: C-DAC ARIES v3.0 Host-Offloaded Proxy Debugger (scripts/com_proxy.py)
References:
  - knowledgebase/optimization/05_DEBUG_PROBE_PRUNING_AND_PROXY_OFFLOAD_RECIPE.md
  - scripts/com9_betaflight_proxy.py
  - src/main/common/crc.c (CRC8_DVB_S2 = 0xD5)
  - src/main/msp/msp.c (MSP_DEBUG cmd=254)
"""

import contextlib
import io
import os
from queue import Queue
import socket
import struct
import sys
import tempfile
import threading
import unittest

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
SCRIPTS_DIR = os.path.join(REPO_ROOT, "scripts")
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

import com_proxy  # noqa: E402


def build_msp1(direction: str, cmd: int, payload: bytes = b"") -> bytes:
    sz = len(payload)
    chk = sz ^ cmd
    for b in payload:
        chk ^= b
    return bytes([0x24, 0x4D, ord(direction), sz, cmd]) + payload + bytes([chk])


def build_msp2(direction: str, cmd: int, payload: bytes = b"", flag: int = 0) -> bytes:
    body = struct.pack("<BHH", flag, cmd, len(payload)) + payload
    crc = com_proxy.crc8_dvb_s2(body)
    return b"$X" + bytes([ord(direction)]) + body + bytes([crc])


class AriesComProxyTest(unittest.TestCase):
    def test_01_prepare_output_files_creates_new_session_folder_and_raw_file(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            log_path, raw_path, session_dir = com_proxy.prepare_output_files(
                port_name="com6",
                log_root=tmpdir,
                enable_raw=True,
                epoch_sec=1796451845,
            )
            self.assertTrue(os.path.isdir(session_dir))
            self.assertEqual(os.path.dirname(log_path), session_dir)
            self.assertEqual(os.path.dirname(raw_path), session_dir)
            self.assertTrue(os.path.basename(session_dir).startswith("com6_"))
            self.assertTrue(log_path.endswith(".log"))
            self.assertTrue(raw_path.endswith("raw_rx.bin"))

            # Explicit -o path also creates missing parent folders
            custom_out = os.path.join(tmpdir, "nested", "dir", "custom.log")
            out2, raw2, dir2 = com_proxy.prepare_output_files(
                port_name="/dev/ttyUSB0",
                out_path=custom_out,
                enable_raw=False,
            )
            self.assertEqual(out2, os.path.abspath(custom_out))
            self.assertIsNone(raw2)
            self.assertTrue(os.path.isdir(dir2))

    def test_02_msp1_and_msp2_split_chunk_reassembly_and_crc_validation(self):
        tracker = com_proxy.StreamFrameTracker()

        # Split an MSP1 cmd=116 (MSP_BOXNAMES) frame across 3 chunks (like USB 64B reads)
        box_payload = b"ARM;FAILSAFE;BEEPER;OSD DISABLE;PREARM;PARALYZE;STICK COMMANDS DISABLE;BEEPER MUTE;READY;"
        frame1 = build_msp1(">", 116, box_payload)
        self.assertEqual(len(box_payload), 89)
        events = []
        events.extend(tracker.feed("RX", frame1[:25], now_mono=1.0))
        events.extend(tracker.feed("RX", frame1[25:80], now_mono=1.01))
        events.extend(tracker.feed("RX", frame1[80:], now_mono=1.02))

        ok_frames = [e for e in events if e.kind == "MSP_OK"]
        self.assertEqual(len(ok_frames), 1)
        self.assertEqual(ok_frames[0].cmd, 116)
        self.assertEqual(tracker.rx_bad_crc, 0)

        # Valid MSPv2 cmd=12300 (MSP2_MCU_INFO)
        frame2 = build_msp2(">", 12300, b"\xFE\x08THEJAS32")
        ev2 = tracker.feed("RX", frame2, now_mono=1.05)
        self.assertEqual(len([e for e in ev2 if e.kind == "MSP_OK" and e.cmd == 12300]), 1)

        # Corrupted MSPv1 CRC triggers BAD_CRC alert
        bad1 = bytearray(build_msp1(">", 104, b"\xE8\x03" * 8))
        bad1[-1] ^= 0xFF
        ev_bad1 = tracker.feed("RX", bytes(bad1), now_mono=1.10)
        self.assertTrue(any(e.kind == "BAD_CRC" for e in ev_bad1))
        self.assertEqual(tracker.rx_bad_crc, 1)

        # Corrupted MSPv2 CRC triggers BAD_CRC alert
        bad2 = bytearray(build_msp2(">", 12294, b"\x02\x00"))
        bad2[-1] ^= 0x01
        ev_bad2 = tracker.feed("RX", bytes(bad2), now_mono=1.15)
        self.assertTrue(any(e.kind == "BAD_CRC" for e in ev_bad2))
        self.assertEqual(tracker.rx_bad_crc, 2)

    def test_03_msp_reject_and_stray_0x02_cli_trap_alerts_ignore_valid_payload_0x02(self):
        tracker = com_proxy.StreamFrameTracker()

        # Valid MSP1 packet whose CRC happens to be 0x02 must NOT trigger stray 0x02 alert
        frame_with_02_payload = build_msp1(">", 150, b"\x02" + b"\x00" * 26)
        ev_ok = tracker.feed("RX", frame_with_02_payload, now_mono=2.0)
        self.assertFalse(any(e.kind == "STRAY_CLI_0X02" for e in ev_ok))

        # Standalone stray 0x02 after MSP traffic triggers STRAY_CLI_0X02
        ev_stray = tracker.feed("RX", b"\x02", now_mono=2.1)
        self.assertTrue(any(e.kind == "STRAY_CLI_0X02" for e in ev_stray))

        # $M! and $X! rejections trigger MSP_REJECT with command name
        rej1 = build_msp1("!", 246, b"")
        rej2 = build_msp2("!", 12294, b"")
        ev_rej = tracker.feed("RX", rej1 + rej2, now_mono=2.2)
        rejs = [e for e in ev_rej if e.kind == "MSP_REJECT"]
        self.assertEqual(len(rejs), 2)
        self.assertIn("MSP_SET_RTC", rejs[0].summary)
        self.assertIn("MSP2_GET_TEXT", rejs[1].summary)

    def test_04_decodes_msp_debug_hbhex_t2frz_and_trap_panic(self):
        tracker = com_proxy.StreamFrameTracker()

        # MSP_DEBUG (cmd=254, 8 x int16_t)
        dbg_vals = (388, 1284, 0, 1, 2, 0, 0, 42)
        dbg_frame = build_msp1(">", 254, struct.pack("<8h", *dbg_vals))
        ev_dbg = tracker.feed("RX", dbg_frame, now_mono=3.0)
        dbg_events = [e for e in ev_dbg if e.kind == "MSP_DEBUG"]
        self.assertEqual(len(dbg_events), 1)
        self.assertIn("d0=388", dbg_events[0].summary)
        self.assertIn("d1=1284", dbg_events[0].summary)

        # Compact [HBHEX ...] heartbeat line
        hb = b"[HBHEX 12500,388,0023DE6C,0,1,0,0,0,1]\r\n"
        ev_hb = tracker.feed("RX", hb, now_mono=3.1)
        self.assertTrue(any(e.kind == "HBHEX" and "maxLoopUs=388" in e.summary for e in ev_hb))

        # Timer 2 Deadman freeze [T2FRZ ...]
        t2 = b"[T2FRZ epc=0x00205634 ra=0x00201122 sp=0x0023DF00]\r\n"
        ev_t2 = tracker.feed("RX", t2, now_mono=3.2)
        self.assertTrue(any(e.kind == "T2FRZ" and "0x00205634" in e.summary for e in ev_t2))

        # Trap panic mcause decode
        trap = b"[FATAL TRAP PANIC]\r\nmcause=0x00000002 mepc=0x00202200 mtval=0x00004501 ra=0x00202100 sp=0x0023DF00\r\n"
        ev_trap = tracker.feed("RX", trap, now_mono=3.3)
        self.assertTrue(
            any(e.kind == "TRAP_PANIC" and "Illegal Instruction" in e.summary for e in ev_trap)
        )

    def test_05_mavlink_v1_and_v2_frame_tagging(self):
        tracker = com_proxy.StreamFrameTracker()
        # MAVLink v1 minimal frame: STX=0xFE, len=2, seq=1, sys=1, comp=1, msgid=0(HEARTBEAT), payload(2), crc(2)
        mav1 = bytes([0xFE, 2, 1, 1, 1, 0, 0xAA, 0xBB, 0x11, 0x22])
        # MAVLink v2 minimal frame: STX=0xFD, len=1, inc=0, cmp=0, seq=2, sys=1, comp=1, msgid=253(STATUSTEXT 3B LE), payload(1), crc(2)
        mav2 = bytes([0xFD, 1, 0, 0, 2, 1, 1, 253, 0, 0, 0x41, 0x33, 0x44])
        ev = tracker.feed("RX", mav1 + mav2, now_mono=4.0)
        mav_ev = [e for e in ev if e.kind == "MAVLINK"]
        self.assertEqual(len(mav_ev), 2)
        self.assertIn("MAV1", mav_ev[0].summary)
        self.assertIn("MAV2", mav_ev[1].summary)

    def test_06_stall_watchdog_triggers_after_2_2s_and_dumps_64_entry_ring(self):
        tracker = com_proxy.StreamFrameTracker(stall_quiet_sec=2.2, stall_hard_sec=8.5)
        for seq in range(70):
            tracker.feed("TX", build_msp1("<", 101), now_mono=10.0 + seq * 0.01)
            if seq < 69:
                tracker.feed("RX", build_msp1(">", 101, b"\x00" * 27), now_mono=10.005 + seq * 0.01)

        # Ring caps at 64 entries
        self.assertEqual(len(tracker.history), 64)

        # Unanswered TX #69 at t=10.69s; last RX at t=10.685s
        self.assertIsNone(tracker.check_stall(now_mono=12.0))
        stall = tracker.check_stall(now_mono=13.0)  # > 2.2s since RX and > 1.2s quiet
        self.assertIsNotNone(stall)
        self.assertIn("[PROXY STALL]", stall)
        self.assertEqual(len(tracker.history), 64)

        # Does not re-trigger repeatedly for same stall
        self.assertIsNone(tracker.check_stall(now_mono=13.5))

        # Recovers once valid RX returns
        tracker.feed("RX", build_msp1(">", 101, b"\x00" * 27), now_mono=14.0)
        self.assertIsNone(tracker.check_stall(now_mono=17.0))

    def test_phase10_mavlink_heartbeat_does_not_count_as_configurator_api_reply(self):
        # Phase 10 UART bytes and the successful Phase 9 API-version reply.
        heartbeat = bytes.fromhex("FD 09 00 00 9F 01 01 00 00 00 00 00 00 00 02 00 40 03 03 2E 37")
        api_reply = bytes.fromhex("24 4D 3E 03 01 00 01 31 32")
        tracker = com_proxy.StreamFrameTracker()
        events = []
        for second in range(3):
            tracker.feed("TX", build_msp1("<", 1), now_mono=10.0 + second)
            events.extend(tracker.feed("RX", heartbeat[:7], now_mono=10.05 + second))
            events.extend(tracker.feed("RX", heartbeat[7:], now_mono=10.07 + second))

        self.assertEqual(sum(e.kind == "MAVLINK" for e in events), 3)
        self.assertFalse(any(e.direction == "RX" and e.kind == "MSP_OK" for e in events))
        bench = com_proxy.StreamFrameTracker()
        bench.feed("TX", build_msp1("<", 1), now_mono=20.0)
        bench.feed("RX", api_reply[:4], now_mono=20.02)
        replies = bench.feed("RX", api_reply[4:], now_mono=20.034)
        self.assertEqual([e.cmd for e in replies if e.kind == "MSP_OK"], [1])

    def test_07_proxy_commands_quiet_hex_and_debug_poll(self):
        log_buf = io.BytesIO()
        stdout_buf = io.StringIO()
        orig_stdout = sys.stdout
        try:
            sys.stdout = stdout_buf
            proxy = com_proxy.SerialBetaflightProxy(
                target_port="COM6",
                target_baud=115200,
                log_file=log_buf,
                echo_stdout=True,
                quiet_hex=True,
            )

            class FakeSerial:
                def __init__(self):
                    self.written = bytearray()
                def write(self, data):
                    self.written.extend(data)
                def flush(self):
                    pass

            fake_ser = FakeSerial()
            proxy.ser = fake_ser
            proxy.active_port = "COM6"
            proxy.active_baud = 115200

            # Log normal MSP traffic -> written to log file, suppressed from stdout under quiet_hex=True
            proxy.log_traffic("TX(COM6) <- WS", build_msp1("<", 104))
            proxy.log_traffic("RX", build_msp1(">", 104, b"\xE8\x03" * 8))
            self.assertIn(b"MSP1(> cmd=104", log_buf.getvalue())
            self.assertNotIn("HEX  :", stdout_buf.getvalue())

            # Local commands :stats, :ring, :debug, :clear
            proxy.handle_local_command(":debug")
            self.assertEqual(bytes(fake_ser.written), build_msp1("<", 254))
            proxy.handle_local_command(":stats")
            proxy.handle_local_command(":ring")
            proxy.handle_local_command(":clear")
            out_txt = stdout_buf.getvalue()
            self.assertIn("[STATS]", out_txt)
            self.assertIn("[RING DUMP", out_txt)
            self.assertIn("[CLEARED]", out_txt)
        finally:
            sys.stdout = orig_stdout


class DualUsbProtocolFramesTest(unittest.TestCase):
    # Real GCS heartbeat and stream-request bytes from the COM9 pulse trace.
    heartbeat = bytes.fromhex("FE 09 29 FF BE 00 00 00 00 00 06 08 00 00 03 1E 76")
    stream_request = bytes.fromhex("FE 06 2A FF BE 42 02 00 00 00 02 01 1F 7D")

    def test_ina219_probe_survives_mixed_binary_chunks_and_stays_off_protocol_clients(self):
        msp = build_msp1(">", 1, b"\x00\x01\x31")
        line = b"[INA219 config[0x00]=0x399F bus[0x02]=0x7E 0x92 | 16.20 V | 4S (estimated) | status=OK reads_ok=20 age_ms=9]"
        tracker = com_proxy.StreamFrameTracker()
        router = com_proxy.ProtocolFrameStream()

        first = self.heartbeat + msp + b"\r\n" + line[:25]
        second = line[25:] + b"\r\n" + self.heartbeat
        first_events = tracker.feed("RX", first)
        events = tracker.feed("RX", second)

        self.assertFalse(any(event.kind == "INA219" for event in first_events))
        self.assertEqual([event.summary for event in events if event.kind == "INA219"], [line.decode()])
        self.assertEqual(router.feed(first) + router.feed(second), [
            ("mavlink", self.heartbeat), ("msp", msp), ("mavlink", self.heartbeat)])

        log = io.BytesIO()
        console = io.StringIO()
        proxy = com_proxy.SerialBetaflightProxy("COM10", 115200, log, quiet_hex=True, dual_usb=True)
        with contextlib.redirect_stdout(console):
            proxy.log_traffic("RX", first)
            proxy.log_traffic("RX", second)
            proxy.log_traffic("RX", b"\r\n" + line + b"\r\n")
        self.assertEqual(console.getvalue().count(line.decode()), 2)
        self.assertIn(line, log.getvalue())

    def test_fragmented_binary_frames_route_in_wire_order(self):
        msp = build_msp2(">", 0x3007, b"\x24\x4d\x3e\xfd\xfe\x02")
        router = com_proxy.ProtocolFrameStream()

        self.assertEqual(router.feed(b"2probe" + self.heartbeat[:4]), [])
        self.assertEqual(router.feed(self.heartbeat[4:] + msp[:5]),
                         [("mavlink", self.heartbeat)])
        self.assertEqual(router.feed(msp[5:] + self.stream_request),
                         [("msp", msp), ("mavlink", self.stream_request)])

    def test_each_client_owns_its_partial_frame_buffer(self):
        msp = build_msp1("<", 1)
        configurator = com_proxy.ProtocolFrameStream()
        mission_planner = com_proxy.ProtocolFrameStream()

        self.assertEqual(configurator.feed(msp[:2]), [])
        self.assertEqual(mission_planner.feed(self.stream_request),
                         [("mavlink", self.stream_request)])
        self.assertEqual(configurator.feed(msp[2:]), [("msp", msp)])

    def test_bad_msp_checksum_keeps_following_packets_independent(self):
        msp = build_msp1("<", 1)
        bad_msp = msp[:-1] + bytes([msp[-1] ^ 0x80])
        router = com_proxy.ProtocolFrameStream()

        self.assertEqual(router.feed(bad_msp + self.heartbeat + msp),
                         [("mavlink", self.heartbeat), ("msp", msp)])

    def test_second_client_and_reconnect_keep_the_first_client_active(self):
        proxy = com_proxy.SerialBetaflightProxy("COM9", 115200, io.BytesIO(),
                                                 echo_stdout=False, dual_usb=True)

        class CaptureSocket:
            def __init__(self):
                self.output = Queue()

            def sendall(self, data):
                self.output.put(data)

            def shutdown(self, _direction):
                self.output.put(b"")

            def close(self):
                pass

        msp_socket, first_gcs_socket, second_gcs_socket = (CaptureSocket() for _ in range(3))
        msp = com_proxy.ClientSession(msp_socket, ("local", 1), "tcp", "msp")
        first_gcs = com_proxy.ClientSession(first_gcs_socket, ("local", 2), "tcp", "mavlink")
        second_gcs = com_proxy.ClientSession(second_gcs_socket, ("local", 3), "tcp", "mavlink")
        for session in (msp, first_gcs, second_gcs):
            self.addCleanup(session.close)
            sender = threading.Thread(target=session.send_queued_data, daemon=True)
            sender.start()
        proxy.set_client(msp, "msp")
        proxy.set_client(first_gcs, "mavlink")
        reply = build_msp1(">", 1, b"\x00\x01\x31")

        proxy.forward_serial_data(reply + self.heartbeat)
        self.assertEqual(msp_socket.output.get(timeout=1), reply)
        self.assertEqual(first_gcs_socket.output.get(timeout=1), self.heartbeat)
        proxy.set_client(second_gcs, "mavlink")
        proxy.forward_serial_data(self.heartbeat + reply)

        self.assertEqual(first_gcs_socket.output.get(timeout=1), b"")
        self.assertEqual(msp_socket.output.get(timeout=1), reply)
        self.assertEqual(second_gcs_socket.output.get(timeout=1), self.heartbeat)

    def test_saturated_client_cannot_hold_the_other_protocol(self):
        proxy = com_proxy.SerialBetaflightProxy("COM9", 115200, io.BytesIO(),
                                                 echo_stdout=False, dual_usb=True)
        peer, stalled_socket = socket.socketpair()
        healthy_peer, healthy_socket = socket.socketpair()
        self.addCleanup(peer.close)
        self.addCleanup(healthy_peer.close)
        msp = com_proxy.ClientSession(stalled_socket, ("local", 1), "tcp", "msp")
        gcs = com_proxy.ClientSession(healthy_socket, ("local", 2), "tcp", "mavlink")
        self.addCleanup(msp.close)
        self.addCleanup(gcs.close)
        proxy.set_client(msp, "msp")
        proxy.set_client(gcs, "mavlink")
        reply = build_msp1(">", 1, b"\x00\x01\x31")
        for _ in range(msp.outgoing.maxsize):
            self.assertTrue(msp.queue_data(reply))

        proxy.forward_serial_data(reply + self.heartbeat)

        self.assertTrue(msp.closed)
        self.assertEqual(gcs.outgoing.get_nowait(), self.heartbeat)
        self.assertFalse(gcs.closed)


if __name__ == "__main__":
    unittest.main(verbosity=2)
