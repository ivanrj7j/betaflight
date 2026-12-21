#!/usr/bin/env python3
"""Unit tests for scripts/replay_fake_bytes.py (proxy log replay & fake-byte injector)."""

import contextlib
import io
import json
import os
import struct
import sys
import tempfile
import unittest

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
SCRIPTS_DIR = os.path.join(REPO_ROOT, "scripts")
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

import com_proxy  # noqa: E402
import replay_fake_bytes as rfb  # noqa: E402

# Real captured outdoor UBX NAV-PVT frame from aries_m10_gps_startup_unittest.cc
CAPTURED_UBX_NAV_PVT = bytes.fromhex(
    "B5 62 01 07 5C 00 20 F2 34 22 EA 07 0C 0C 0F 18 25 37 1F 00 00 00 10 FC E4 0B 03 01 AA 06 "
    "65 68 AB 2D 56 9D FE 05 B5 F0 FE FF 78 60 00 00 FD 0B 00 00 AC 1D 00 00 42 FE FF FF F8 FE FF FF "
    "74 00 00 00 07 02 00 00 CC 03 22 02 69 02 00 00 BD 3E 2F 00 21 01 00 00 5C 40 56 2F 00 00 00 00 "
    "00 00 00 00 86 A0"
)
# Real packed 16-channel CRSF fixture from aries_er8_capture_unittest.py
CAPTURED_CRSF_VALUES = (172, 992, 1811, 0, 2047, 300, 400, 500, 600, 700, 800, 900, 1000, 1100, 1200, 1300)
CAPTURED_CRSF_FRAME = bytes.fromhex("c81816ac00dfc401f07f9640863e58e215c808873e26c292a291")


def ubx_fletcher(body: bytes) -> bytes:
    ck_a = 0
    ck_b = 0
    for b in body:
        ck_a = (ck_a + b) & 0xFF
        ck_b = (ck_b + ck_a) & 0xFF
    return bytes((ck_a, ck_b))


class ReplayFakeBytesTest(unittest.TestCase):
    def test_parse_proxy_log_extracts_tx_rx_hex_skips_text_and_handles_midnight(self):
        # Arrange: mixed MSP TX/RX hex entries, text block, and midnight wrap.
        sample = "\n".join([
            "[23:59:59.500] [PROXY READY] Target=COM10 @ 115200",
            "[23:59:59.900] [TX(COM10) <- WS 6B MSP1(< cmd=1 len=0)]",
            "  HEX  : 24 4D 3C 00 01 01",
            "[23:59:59.950] [RX <- COM9 12B TEXT]",
            "[HBHEX 1,2,3,4,5,6,7,8,1]",
            "[00:00:00.100] [RX 9B MSP1(> cmd=1 len=3)]",
            "  HEX  : 24 4D 3E 03 01 00 01 31 32",
        ]) + "\n"
        with tempfile.NamedTemporaryFile("w", suffix=".log", delete=False) as tf:
            tf.write(sample)
            log_path = tf.name
        try:
            # Act: parse both directions and filtered RX only.
            all_chunks, skipped = rfb.parse_proxy_log(log_path, direction="both")
            rx_chunks, _ = rfb.parse_proxy_log(log_path, direction="rx")
        finally:
            os.unlink(log_path)

        # Assert: timestamps stay monotonic across midnight and text is counted.
        self.assertEqual(skipped, 1)
        self.assertEqual(len(all_chunks), 2)
        self.assertEqual(all_chunks[0].direction, "TX")
        self.assertEqual(all_chunks[0].data, bytes.fromhex("24 4D 3C 00 01 01"))
        self.assertEqual(all_chunks[1].direction, "RX")
        self.assertEqual(all_chunks[1].data, bytes.fromhex("24 4D 3E 03 01 00 01 31 32"))
        self.assertAlmostEqual(all_chunks[1].time_ms - all_chunks[0].time_ms, 200.0, places=3)
        self.assertEqual(len(rx_chunks), 1)

    def test_synth_ubx_nav_pvt_matches_firmware_offsets_and_checksum(self):
        # Arrange / Act: generate 2 consecutive frames (must increment iTOW).
        data = rfb.synth_ubx_nav_pvt(count=2, fix_type=3, sats=6, lat_e7=100572502, lon_e7=766208101)
        self.assertEqual(len(data), 200)
        f0, f1 = data[:100], data[100:]

        # Assert: exact checksum on real captured frame proves helper matches silicon wire format.
        self.assertEqual(ubx_fletcher(CAPTURED_UBX_NAV_PVT[2:-2]), CAPTURED_UBX_NAV_PVT[-2:])
        self.assertEqual(f0[:6], bytes.fromhex("B5 62 01 07 5C 00"))
        self.assertEqual(ubx_fletcher(f0[2:-2]), f0[-2:])
        self.assertEqual(ubx_fletcher(f1[2:-2]), f1[-2:])
        itow0 = struct.unpack_from("<I", f0, 6)[0]
        itow1 = struct.unpack_from("<I", f1, 6)[0]
        self.assertGreater(itow1, itow0)
        self.assertEqual(f0[6 + 20], 3)   # fixType
        self.assertEqual(f0[6 + 21], 1)   # flags.gnssFixOK
        self.assertEqual(f0[6 + 23], 6)   # numSV
        self.assertEqual(struct.unpack_from("<ii", f0, 6 + 24), (766208101, 100572502))

    def test_synth_crsf_matches_captured_packed_frame_byte_for_byte(self):
        # Arrange / Act: build using exact values from er8 capture unit test.
        frame = rfb.synth_crsf_channels(channels=CAPTURED_CRSF_VALUES, count=1)

        # Assert: bit-for-bit identical including DVB-S2 CRC8.
        self.assertEqual(frame, CAPTURED_CRSF_FRAME)

    def test_synth_msp_and_mavlink2_decode_cleanly_in_com_proxy(self):
        # Arrange: MSPv1 reply + MAVLink v2 heartbeat (CRC_EXTRA=50).
        msp = rfb.synth_msp1(cmd=1, direction=">", payload=b"\x00\x01\x31", count=1)
        mav = rfb.synth_mavlink2_heartbeat(count=2)

        # Assert: MSP decoded valid; MAVLink v2 frames match expected 21-byte layout & CRC.
        res_msp = rfb.feed_proxy([rfb.ByteChunk(0.0, "RX", msp)])
        self.assertEqual(res_msp["bad_crc"], 0)
        self.assertEqual(res_msp["stream_protocols"], {"msp": 1})

        self.assertEqual(len(mav), 42)
        self.assertEqual(mav[0], 0xFD)
        self.assertEqual(mav[1], 9)
        self.assertEqual(mav[7:10], b"\x00\x00\x00")
        res_mav = rfb.feed_proxy([rfb.ByteChunk(0.0, "RX", mav)])
        self.assertEqual(res_mav["bad_crc"], 0)
        self.assertEqual(res_mav["stream_protocols"], {"mavlink": 2})

    def test_fault_injection_is_deterministic_and_proxy_catches_bad_crc(self):
        # Arrange: valid MSP frame.
        base = rfb.synth_msp1(cmd=2, direction=">", payload=b"BTFL", count=1)

        # Act: bitflip with same seed twice must match; bad CRC must trip StreamFrameTracker.
        mut_a = rfb.inject_faults(base, seed=42, noise_prefix=3, bitflip=1)
        mut_b = rfb.inject_faults(base, seed=42, noise_prefix=3, bitflip=1)
        self.assertEqual(mut_a, mut_b)
        self.assertEqual(len(mut_a), len(base) + 3)

        # Flip specifically inside the MSP body so CRC check fails deterministically.
        corrupt = bytearray(base)
        corrupt[-1] ^= 0x01
        report = rfb.feed_proxy([rfb.ByteChunk(0.0, "RX", bytes(corrupt))])
        self.assertEqual(report["bad_crc"], 1)
        self.assertEqual(report["stream_protocols"], {})

    def test_gap_ms_triggers_protocol_stream_partial_frame_reset_without_leaking_clock(self):
        # Arrange: split one valid MSP frame across a 150 ms gap (> 100 ms timeout).
        frame = rfb.synth_msp1(cmd=1, direction=">", payload=b"\x00\x01\x31", count=1)
        orig_mono = com_proxy.time.monotonic
        chunks = [
            rfb.ByteChunk(0.0, "RX", frame[:4]),
            rfb.ByteChunk(150.0, "RX", frame[4:]),
        ]

        # Act: replay with deterministic virtual clock.
        report = rfb.feed_proxy(chunks)

        # Assert: partial prefix was cleared after >= 100 ms gap and clock restored.
        self.assertEqual(report["stream_protocols"], {})
        self.assertIs(com_proxy.time.monotonic, orig_mono)

    def test_chunk_and_fuzz_splits_preserve_all_bytes_and_order(self):
        payload = rfb.synth_msp1(cmd=3, direction=">", payload=b"ARIESV3_PAYLOAD", count=2)
        src = [rfb.ByteChunk(0.0, "RX", payload)]

        fixed = rfb.rechunk(src, chunk_size=5, fuzz_splits=False, seed=7, gap_ms=None)
        fuzzed = rfb.rechunk(src, chunk_size=0, fuzz_splits=True, seed=7, gap_ms=10.0)
        fuzzed2 = rfb.rechunk(src, chunk_size=0, fuzz_splits=True, seed=7, gap_ms=10.0)

        self.assertEqual(b"".join(c.data for c in fixed), payload)
        self.assertTrue(all(len(c.data) <= 5 for c in fixed))
        self.assertEqual(b"".join(c.data for c in fuzzed), payload)
        self.assertEqual(fuzzed, fuzzed2)
        self.assertEqual(fuzzed[1].time_ms - fuzzed[0].time_ms, 10.0)

    def test_invalid_inputs_fail_fast(self):
        with self.assertRaises(ValueError):
            rfb.inject_faults(b"\x01\x02", seed=0, bitflip=17)
        with self.assertRaises(ValueError):
            rfb.inject_faults(b"\x01\x02", seed=0, drop=3)
        with self.assertRaises(ValueError):
            rfb.inject_faults(b"\x01\x02", seed=0, truncate=3)
        with self.assertRaises(ValueError):
            rfb.parse_hex_bytes("ZZ 01")
        with self.assertRaises(ValueError):
            rfb.synth_crsf_channels(channels=(992,) * 15)
        with self.assertRaises(ValueError):
            rfb.rechunk([], chunk_size=-1)

    def test_c_array_and_cli_json_output_against_real_proxy_log_if_present(self):
        # Verify c-array formatter.
        c_out = rfb.format_c_array(b"\xB5\x62\x01")
        self.assertIn("static const uint8_t fake_bytes[3]", c_out)
        self.assertIn("0xB5, 0x62, 0x01", c_out)

        # Replay a real historical COM10 MSP proxy log if present in workspace.
        log_path = os.path.join(REPO_ROOT, "tempfiles", "older files", "com10_20261218_085932_proxy.log")
        if os.path.isfile(log_path):
            stdout = io.StringIO()
            with contextlib.redirect_stdout(stdout):
                rc = rfb.main(["--log", log_path, "--direction", "both", "--target", "proxy", "--json"])
            self.assertEqual(rc, 0)
            summary = json.loads(stdout.getvalue())
            self.assertGreater(summary["chunks"], 0)
            self.assertGreater(summary["bytes"], 0)
            self.assertGreater(summary["stream_protocols"].get("msp", 0), 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
