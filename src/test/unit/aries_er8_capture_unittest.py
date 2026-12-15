"""Test-first contract for raw ER8 capture and CRSF decoding on the host."""

import binascii
import io
import struct
import unittest

from scripts.er8_uart1_capture import CaptureSession


BOOT = 0
RAW = 1
COUNTERS = 2
CHANNEL_VALUES = (172, 992, 1811, 0, 2047, 300, 400, 500,
                  600, 700, 800, 900, 1000, 1100, 1200, 1300)
CHANNEL_FRAME = bytes.fromhex('c81816ac00dfc401f07f9640863e58e215c808873e26c292a291')
EXTENDED_CHANNEL_FRAME = bytes.fromhex('c81916ac00dfc401f07f9640863e58e215c808873e26c292a203c2')
LINK_FRAME = bytes.fromhex('c80c14505562f9010a03465f0626')
UNKNOWN_FRAME = bytes.fromhex('c8053b00c800f3')


def bridge_record(kind, sequence, payload=b'', timestamp_ms=0, corrupt_crc=False):
    """Construct a wire fixture independently of the host and firmware encoders."""
    body = struct.pack('<BBIIH', 1, kind, sequence, timestamp_ms, len(payload)) + payload
    crc = binascii.crc_hqx(body, 0xFFFF) ^ int(corrupt_crc)
    output = bytearray((0,))
    block_start = 0
    for value in body + struct.pack('<H', crc):
        if value == 0:
            output[block_start] = len(output) - block_start
            block_start = len(output)
            output.append(0)
        else:
            output.append(value)
            if len(output) - block_start == 255:
                output[block_start] = 255
                block_start = len(output)
                output.append(0)
    output[block_start] = len(output) - block_start
    return bytes(output) + b'\x00'


class Er8CaptureTest(unittest.TestCase):
    def setUp(self):
        self.raw = io.BytesIO()
        self.capture = CaptureSession(self.raw)

    def test_fragmented_usb_records_preserve_non_crsf_bytes(self):
        # Bridge reads can end at any byte. Losing noise hides a wiring fault.
        payload = bytes(range(256))
        wire = bridge_record(BOOT, 0) + bridge_record(RAW, 1, payload)

        for index in range(0, len(wire), 7):
            self.capture.feed(wire[index:index + 7], now_ms=10)

        self.assertEqual(payload, self.raw.getvalue())
        status = self.capture.snapshot(now_ms=10)
        self.assertEqual('serial_unrecognized', status['state'])
        self.assertEqual(256, status['raw_bytes'])
        self.assertEqual(0, status['bridge_errors'])

    def test_packed_channels_cross_record_boundary_and_decode_all_channels(self):
        # A USB record boundary can split any bit-packed servo value.
        head = bridge_record(RAW, 0, CHANNEL_FRAME[:9])
        tail = bridge_record(RAW, 1, CHANNEL_FRAME[9:] + EXTENDED_CHANNEL_FRAME)

        self.capture.feed(head, now_ms=40)
        self.assertIsNone(self.capture.snapshot(now_ms=40)['channels'])
        self.capture.feed(tail, now_ms=41)

        status = self.capture.snapshot(now_ms=41)
        self.assertEqual(CHANNEL_FRAME + EXTENDED_CHANNEL_FRAME, self.raw.getvalue())
        self.assertEqual('rc_active', status['state'])
        self.assertEqual(CHANNEL_VALUES, tuple(status['channels']))
        self.assertEqual(2, status['frame_counts'][0x16])

    def test_link_statistics_show_rf_mode_and_signed_signal_metrics(self):
        wire = bridge_record(RAW, 0, LINK_FRAME)

        self.capture.feed(wire, now_ms=100)

        status = self.capture.snapshot(now_ms=100)
        self.assertEqual('crsf_seen', status['state'])
        self.assertIsNone(status['channels'])
        self.assertEqual(10, status['link']['rf_mode'])
        self.assertEqual((-80, -85), tuple(status['link']['uplink_rssi_dbm']))
        self.assertEqual(98, status['link']['uplink_lq'])
        self.assertEqual(-7, status['link']['uplink_snr_db'])

    def test_invalid_crsf_length_and_crc_recover_without_losing_raw(self):
        # A false header must not hold the parser past a valid stick report.
        bad_crc = CHANNEL_FRAME[:-1] + bytes([CHANNEL_FRAME[-1] ^ 0x80])
        stream = b'\xc8\x01\xc8\xff' + bad_crc + UNKNOWN_FRAME + CHANNEL_FRAME

        self.capture.feed(bridge_record(RAW, 0, stream), now_ms=55)

        status = self.capture.snapshot(now_ms=55)
        self.assertEqual(stream, self.raw.getvalue())
        self.assertGreaterEqual(status['crsf_length_errors'], 2)
        self.assertGreaterEqual(status['crsf_crc_errors'], 1)
        self.assertEqual(1, status['frame_counts'][0x3B])
        self.assertEqual(1, status['frame_counts'][0x16])

    def test_bad_bridge_crc_and_sequence_gap_reset_partial_crsf_frame(self):
        # Joining fragments across a missing record could show false stick data.
        start = bridge_record(RAW, 0, CHANNEL_FRAME[:8])
        broken = bridge_record(RAW, 1, b'bad', corrupt_crc=True)
        end = bridge_record(RAW, 2, CHANNEL_FRAME[8:] + LINK_FRAME)

        self.capture.feed(start + broken + end, now_ms=300)

        status = self.capture.snapshot(now_ms=300)
        self.assertEqual(CHANNEL_FRAME + LINK_FRAME, self.raw.getvalue())
        self.assertEqual(1, status['bridge_errors'])
        self.assertEqual(1, status['missing_records'])
        self.assertIsNone(status['channels'])
        self.assertEqual(1, status['frame_counts'][0x14])

    def test_counters_distinguish_overrun_framing_error_and_software_drop(self):
        payload = struct.pack('<6I', 1010, 2, 3, 4, 5, 7)

        self.capture.feed(bridge_record(COUNTERS, 0, payload), now_ms=500)

        self.assertEqual(b'', self.raw.getvalue())
        self.assertEqual({
            'rx_bytes': 1010, 'overrun_events': 2, 'parity_errors': 3,
            'framing_errors': 4, 'break_events': 5, 'dropped_bytes': 7,
        }, self.capture.snapshot(now_ms=500)['uart'])

    def test_uart_loss_counter_change_invalidates_a_split_frame(self):
        # An overrun can drop a byte before the USB transport sees it.
        prefix = bridge_record(RAW, 0, CHANNEL_FRAME[:12])
        loss = bridge_record(COUNTERS, 1, struct.pack('<6I', 12, 1, 0, 0, 0, 0))
        suffix = bridge_record(RAW, 2, CHANNEL_FRAME[12:] + LINK_FRAME)

        self.capture.feed(prefix + loss + suffix, now_ms=120)

        status = self.capture.snapshot(now_ms=120)
        self.assertEqual(CHANNEL_FRAME + LINK_FRAME, self.raw.getvalue())
        self.assertIsNone(status['channels'])
        self.assertEqual(1, status['uart']['overrun_events'])
        self.assertEqual(1, status['frame_counts'][0x14])

    def test_rc_ages_out_while_link_frames_continue_and_recovers(self):
        self.assertEqual('no_data', self.capture.snapshot(now_ms=0)['state'])
        self.capture.feed(bridge_record(RAW, 0, CHANNEL_FRAME + LINK_FRAME), now_ms=100)
        self.capture.feed(bridge_record(RAW, 1, LINK_FRAME), now_ms=1100)

        stale = self.capture.snapshot(now_ms=1100)
        self.assertEqual('rc_stale', stale['state'])
        self.assertIsNone(stale['channels'])
        self.assertEqual(10, stale['link']['rf_mode'])

        self.capture.feed(bridge_record(RAW, 2, CHANNEL_FRAME), now_ms=1101)
        self.assertEqual('rc_active', self.capture.snapshot(now_ms=1101)['state'])

    def test_boot_and_sequence_wrap_avoid_false_missing_records(self):
        self.capture.feed(bridge_record(RAW, 0xFFFFFFFF, CHANNEL_FRAME), now_ms=10)
        self.capture.feed(bridge_record(RAW, 0, LINK_FRAME), now_ms=11)
        self.capture.feed(bridge_record(BOOT, 0), now_ms=12)

        status = self.capture.snapshot(now_ms=12)
        self.assertEqual(0, status['missing_records'])
        self.assertEqual('no_data', status['state'])
        self.assertIsNone(status['channels'])
        self.assertIsNone(status['link'])
        self.assertEqual(CHANNEL_FRAME + LINK_FRAME, self.raw.getvalue())

    def test_continuous_stream_retains_all_bytes_under_mixed_usb_reads(self):
        payload = bytes(range(256))
        # 262 KiB plus overhead forces the parser to release completed records.
        wire = b''.join(bridge_record(RAW, seq, payload) for seq in range(1048))

        for index in range(0, len(wire), 1943):
            self.capture.feed(wire[index:index + 1943], now_ms=index)

        status = self.capture.snapshot(now_ms=len(wire))
        self.assertEqual(payload * 1048, self.raw.getvalue())
        self.assertEqual(0, status['bridge_errors'])
        self.assertEqual(0, status['missing_records'])


if __name__ == '__main__':
    unittest.main()
