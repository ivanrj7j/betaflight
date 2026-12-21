"""Host-side tests for the bidirectional MAVLink journal."""

import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))

import com_proxy
from mavlink_ground_logger import MavlinkGroundLogger

try:
    from pymavlink.dialects.v20 import ardupilotmega as mavlink
except ImportError:
    mavlink = None


@unittest.skipIf(mavlink is None, "pymavlink is required for real wire fixtures")
class MavlinkGroundLoggerTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "flight.jsonl"
        self.output = io.BytesIO()
        self.autopilot = mavlink.MAVLink(self.output, srcSystem=1, srcComponent=1)
        self.gcs = mavlink.MAVLink(self.output, srcSystem=255, srcComponent=190)

    def wire(self, encoder, msg, v1=False):
        encoder.send(msg, force_mavlink1=v1)
        wire = self.output.getvalue()
        self.output.seek(0)
        self.output.truncate(0)
        return wire

    def heartbeat(self, v1=False):
        return self.wire(self.autopilot, mavlink.MAVLink_heartbeat_message(2, 0, 128, 4, 4, 3), v1)

    def entries(self):
        return [json.loads(line) for line in self.path.read_text().splitlines()]

    def logger(self, **kwargs):
        log = MavlinkGroundLogger(self.path, com_proxy.ProtocolFrameStream, **kwargs)
        self.addCleanup(log.close)
        return log

    def test_records_fragmented_v1_telemetry_and_signed_v2_command_with_msp_present(self):
        # Mixed traffic and a signed GCS command must leave both wire paths intact.
        log = self.logger()
        rx = self.heartbeat(v1=True)
        self.gcs.signing.secret_key = bytes(range(32))
        self.gcs.signing.sign_outgoing = True
        mission = self.wire(self.gcs, mavlink.MAVLink_mission_count_message(1, 1, 5))
        ack = self.wire(self.autopilot, mavlink.MAVLink_mission_ack_message(255, 190, 0))
        msp = b"$M>\x00\x01\x01"

        log.capture("RX", msp + rx[:4])
        log.capture("TX", mission[:8])
        log.capture("RX", rx[4:] + ack)
        log.capture("TX", mission[8:])
        self.assertIsNone(log.close())

        records = [row for row in self.entries() if row["kind"] == "mavlink"]
        self.assertEqual([(r["direction"], r["message"]) for r in records],
                         [("RX", "HEARTBEAT"), ("RX", "MISSION_ACK"), ("TX", "MISSION_COUNT")])
        self.assertEqual([bytes.fromhex(r["raw_hex"]) for r in records], [rx, ack, mission])
        self.assertEqual(records[0]["version"], 1)
        self.assertEqual(records[0]["fields"]["base_mode"], 128)
        self.assertTrue(records[2]["signature_present"])
        self.assertEqual((records[2]["system"], records[2]["component"]), (255, 190))
        self.assertEqual(records[2]["fields"]["count"], 5)
        self.assertEqual(self.entries()[-1]["kind"], "capture_finished")

    def test_records_corruption_sequence_discontinuity_and_reconnect(self):
        log = self.logger()
        start = self.heartbeat()
        corrupt = bytearray(self.heartbeat())
        corrupt[-1] ^= 0x80
        lost = self.heartbeat()
        recovered = self.heartbeat()
        self.autopilot.seq = 0
        restarted = self.heartbeat()

        log.capture("RX", start + corrupt + recovered + lost[:5])
        log.event("serial_disconnected")
        log.event("serial_connected", port="COM9")
        log.capture("RX", restarted)
        log.close()

        records = [row for row in self.entries() if row["kind"] == "mavlink"]
        self.assertEqual(len(records), 4)
        self.assertIn("decode_error", records[1])
        self.assertEqual(records[2]["expected_sequence"], 1)
        self.assertNotIn("expected_sequence", records[3])
        partial = next(row for row in self.entries() if row["kind"] == "partial_frame")
        self.assertEqual(partial["raw_hex"], lost[:5].hex())
        self.assertEqual(partial["reason"], "serial_disconnected")

    def test_unknown_message_preserves_bytes_without_preventing_later_decode(self):
        log = self.logger()
        unknown = bytes.fromhex("fd000000000101fffffe0000")
        heartbeat = self.heartbeat()

        log.capture("RX", unknown + heartbeat)
        self.assertIsNone(log.close())
        records = [row for row in self.entries() if row["kind"] == "mavlink"]
        self.assertEqual(records[0]["raw_hex"], unknown.hex())
        self.assertTrue(records[0]["message"].startswith("UNKNOWN_"))
        self.assertEqual(records[1]["message"], "HEARTBEAT")

    def test_proxy_records_accepted_writes_and_rejected_attempts_separately(self):
        log = self.logger()
        proxy = com_proxy.SerialBetaflightProxy("COM9", 115200, io.BytesIO(),
                                               echo_stdout=False, mavlink_logger=log)
        command = self.wire(self.gcs, mavlink.MAVLink_command_long_message(1, 1, 400, 0, 0, 0, 0, 0, 0, 0, 0))

        class Serial:
            def write(self, data):
                if proxy.reconnect_requested:
                    return len(data)
                raise OSError("test disconnection")

            def flush(self):
                pass

        self.assertFalse(proxy.write_serial(command))
        proxy.ser = Serial()
        self.assertTrue(proxy.write_serial(command))
        proxy.reconnect_requested = False
        self.assertFalse(proxy.write_serial(command))
        log.close()

        self.assertEqual([row["kind"] for row in self.entries()],
                         ["capture_started", "serial_tx_unavailable", "mavlink", "serial_tx_error", "capture_finished"])
        self.assertEqual(self.entries()[2]["fields"]["command"], 400)

    def test_full_queue_drops_journal_data_and_flushes_after_recovery(self):
        barrier = threading.Event()
        worker_waiting = threading.Event()
        original = MavlinkGroundLogger._write

        def pause_on_first_entry(log, entry):
            if entry["kind"] == "capture_started":
                worker_waiting.set()
                barrier.wait(3)
            original(log, entry)

        with patch.object(MavlinkGroundLogger, "_write", pause_on_first_entry), contextlib.redirect_stderr(io.StringIO()):
            log = self.logger(queue_size=1)
            try:
                self.assertTrue(worker_waiting.wait(2))
                log.capture("RX", self.heartbeat())
                log.capture("RX", self.heartbeat())
            finally:
                barrier.set()
            self.assertIsNone(log.close())

        self.assertEqual([row["kind"] for row in self.entries()],
                         ["capture_started", "mavlink", "capture_gap", "capture_finished"])
        self.assertEqual(self.entries()[-2]["dropped_chunks_or_events"], 1)

    def test_failed_output_is_reported_and_existing_journal_is_protected(self):
        with patch.object(MavlinkGroundLogger, "_write", side_effect=OSError("disk full")), contextlib.redirect_stderr(io.StringIO()):
            log = self.logger()
            self.assertEqual(log.close(), "disk full")
        with self.assertRaises(FileExistsError):
            self.logger()


if __name__ == "__main__":
    unittest.main()
