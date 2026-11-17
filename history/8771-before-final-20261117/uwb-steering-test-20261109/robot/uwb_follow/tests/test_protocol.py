from __future__ import annotations

import unittest

from helpers import heartbeat_bytes, location_bytes
from uwb_follow.protocol import (
    HEARTBEAT_FRAME_LEN,
    LOCATION_FRAME_LEN,
    MAX_BUFFER_BYTES,
    FrameAssembler,
    HeartbeatFrame,
    LocationFrame,
    SequenceTracker,
)


SAMPLE_1 = bytes.fromhex(
    "FF FF FF FF 00 25 00 0B 20 01 01 00 00 00 AA A2 00 00 AA A1 "
    "00 00 00 19 00 12 FF CA 12 34 00 0B 00 00 00 00 1E"
)
SAMPLE_2 = bytes.fromhex(
    "FF FF FF FF 00 25 00 27 20 01 01 00 00 00 AA A2 00 00 AA A1 "
    "00 00 00 62 FF D9 00 0D 12 34 00 27 00 00 00 00 69"
)

# Captured from the dog UARTs on 2026-11-06; firmware reports VersionID 0x0102.
REAL_A = bytes.fromhex(
    "FFFFFFFF002537ac200101020000153c0000153b0000010b003c000e12340730c700000075"
)
REAL_B = bytes.fromhex(
    "FFFFFFFF002535e0200101020000153b0000153b000000a40007000b12340730ca000000a1"
)


class VendorSampleTest(unittest.TestCase):
    def test_first_vendor_sample(self) -> None:
        output = FrameAssembler().feed(SAMPLE_1, 10.0)
        self.assertEqual(len(output.frames), 1)
        frame = output.frames[0]
        self.assertIsInstance(frame, LocationFrame)
        assert isinstance(frame, LocationFrame)
        self.assertEqual(frame.sequence_id, 11)
        self.assertEqual(frame.version_id, 0x0100)
        self.assertTrue(frame.version_known)
        self.assertEqual(frame.anchor_id, 0xAAA2)
        self.assertEqual(frame.tag_id, 0xAAA1)
        self.assertEqual(frame.distance_cm, 25)
        self.assertAlmostEqual(frame.distance_m, 0.25)
        self.assertEqual(frame.azimuth_deg, 18)
        self.assertEqual(frame.elevation_deg, -54)
        self.assertEqual(frame.tag_status, 0x1234)
        self.assertEqual(frame.batch_sn, 11)
        self.assertEqual(frame.reserve, b"\x00\x00\x00\x00")

    def test_second_vendor_sample_negative_angle(self) -> None:
        output = FrameAssembler().feed(SAMPLE_2, 11.0)
        frame = output.frames[0]
        assert isinstance(frame, LocationFrame)
        self.assertEqual(frame.sequence_id, 39)
        self.assertEqual(frame.distance_cm, 98)
        self.assertEqual(frame.azimuth_deg, -39)
        self.assertEqual(frame.elevation_deg, 13)


class CapturedFirmwareTest(unittest.TestCase):
    """Real dog firmware uses VersionID 0x0102 with the documented layout."""

    def test_port_a_frame_is_accepted(self) -> None:
        output = FrameAssembler().feed(REAL_A, 12.0)
        self.assertEqual(output.rejects, ())
        frame = output.frames[0]
        assert isinstance(frame, LocationFrame)
        self.assertEqual(frame.version_id, 0x0102)
        self.assertTrue(frame.version_known)
        self.assertEqual(frame.sequence_id, 14252)
        self.assertEqual(frame.anchor_id, 5436)
        self.assertEqual(frame.tag_id, 5435)
        self.assertEqual(frame.distance_cm, 267)
        self.assertAlmostEqual(frame.distance_m, 2.67)
        self.assertEqual(frame.azimuth_deg, 60)
        self.assertEqual(frame.elevation_deg, 14)
        self.assertEqual(frame.tag_status, 0x1234)
        self.assertEqual(frame.batch_sn, 1840)

    def test_port_b_frame_is_accepted(self) -> None:
        frame = FrameAssembler().feed(REAL_B, 12.0).frames[0]
        assert isinstance(frame, LocationFrame)
        self.assertTrue(frame.version_known)
        self.assertEqual(frame.anchor_id, 5435)
        self.assertEqual(frame.tag_id, 5435)
        self.assertEqual(frame.distance_cm, 164)
        self.assertEqual(frame.azimuth_deg, 7)
        self.assertEqual(frame.elevation_deg, 11)


class FramingTest(unittest.TestCase):
    def test_split_packet_is_assembled(self) -> None:
        assembler = FrameAssembler()
        frames = []
        for index in range(len(SAMPLE_1)):
            output = assembler.feed(SAMPLE_1[index : index + 1], 20.0 + index * 0.001)
            frames.extend(output.frames)
        self.assertEqual(len(frames), 1)
        self.assertEqual(assembler.buffered_bytes, 0)

    def test_sticky_packets_and_noise(self) -> None:
        assembler = FrameAssembler()
        output = assembler.feed(b"\x00\x11" + SAMPLE_1 + SAMPLE_2, 30.0)
        self.assertEqual(len(output.frames), 2)
        self.assertEqual(assembler.noise_bytes, 2)
        self.assertEqual(assembler.buffered_bytes, 0)

    def test_bad_checksum_is_rejected_then_recovers(self) -> None:
        assembler = FrameAssembler()
        bad = location_bytes(checksum=0x00)
        output = assembler.feed(bad, 40.0)
        self.assertEqual(output.frames, ())
        self.assertEqual([reject.reason for reject in output.rejects], ["checksum"])
        output = assembler.feed(SAMPLE_1, 40.1)
        self.assertEqual(len(output.frames), 1)

    def test_invalid_length_is_bounded_and_recovers(self) -> None:
        assembler = FrameAssembler()
        output = assembler.feed(b"\xff\xff\xff\xff\x00\x05" + b"junk!" + SAMPLE_1, 50.0)
        self.assertEqual([reject.reason for reject in output.rejects], ["invalid_length"])
        self.assertEqual(len(output.frames), 1)

    def test_location_frame_with_wrong_declared_length(self) -> None:
        assembler = FrameAssembler()
        output = assembler.feed(location_bytes(length=0x0020), 51.0)
        self.assertEqual(output.frames, ())
        self.assertIn("invalid_length", [reject.reason for reject in output.rejects])

    def test_unknown_command_is_rejected(self) -> None:
        assembler = FrameAssembler()
        unknown = b"\xff\xff\xff\xff" + b"\x00\x0a\x00\x01\x30\x01"
        output = assembler.feed(unknown + SAMPLE_1, 60.0)
        self.assertEqual([reject.reason for reject in output.rejects], ["unknown_command"])
        self.assertEqual(len(output.frames), 1)

    def test_unknown_version_is_flagged_not_silently_trusted(self) -> None:
        frame = location_bytes(version=0x0200)
        output = FrameAssembler().feed(frame, 70.0)
        parsed = output.frames[0]
        assert isinstance(parsed, LocationFrame)
        self.assertFalse(parsed.version_known)
        self.assertEqual(parsed.version_id, 0x0200)

    def test_heartbeat(self) -> None:
        output = FrameAssembler().feed(heartbeat_bytes(), 80.0)
        self.assertEqual(len(output.frames), 1)
        heartbeat = output.frames[0]
        assert isinstance(heartbeat, HeartbeatFrame)
        self.assertEqual(heartbeat.sequence_id, 11)
        self.assertEqual(heartbeat.anchor_id, 0xAAA1)
        self.assertEqual(heartbeat.version_id, 0x0101)
        self.assertTrue(heartbeat.version_known)
        self.assertEqual(len(heartbeat.raw), HEARTBEAT_FRAME_LEN)

    def test_heartbeat_wrong_length(self) -> None:
        assembler = FrameAssembler()
        output = assembler.feed(heartbeat_bytes(length=0x000F), 81.0)
        self.assertEqual(output.frames, ())
        self.assertIn("invalid_length", [reject.reason for reject in output.rejects])

    def test_noise_does_not_grow_buffer_without_bound(self) -> None:
        assembler = FrameAssembler()
        output = assembler.feed(b"\xaa" * 10000, 90.0)
        self.assertEqual(output.frames, ())
        self.assertLessEqual(assembler.buffered_bytes, MAX_BUFFER_BYTES)
        self.assertGreater(assembler.noise_bytes, 9000)

    def test_location_frame_length_constant(self) -> None:
        self.assertEqual(len(SAMPLE_1), LOCATION_FRAME_LEN)


class AssemblyTimeTest(unittest.TestCase):
    def test_normal_split_within_the_limit_is_accepted(self) -> None:
        assembler = FrameAssembler()
        output = assembler.feed(SAMPLE_1[:36], 100.0)
        self.assertEqual(output.frames, ())
        output = assembler.feed(SAMPLE_1[36:], 100.05)
        self.assertEqual(len(output.frames), 1)

    def test_cross_time_tail_is_rejected_as_assembly_timeout(self) -> None:
        assembler = FrameAssembler()
        assembler.feed(SAMPLE_1[:36], 1000.0)
        output = assembler.feed(SAMPLE_1[36:], 1010.0)
        self.assertEqual(output.frames, ())
        self.assertIn("assembly_timeout", [reject.reason for reject in output.rejects])
        self.assertLess(assembler.buffered_bytes, 6)

    def test_new_complete_frame_after_timeout_is_still_recognised(self) -> None:
        assembler = FrameAssembler()
        assembler.feed(SAMPLE_1[:36], 1000.0)
        assembler.feed(SAMPLE_1[36:], 1010.0)
        output = assembler.feed(SAMPLE_2, 1010.1)
        self.assertEqual(len(output.frames), 1)
        frame = output.frames[0]
        assert isinstance(frame, LocationFrame)
        self.assertEqual(frame.sequence_id, 39)

    def test_old_noise_before_a_new_frame_does_not_poison_it(self) -> None:
        assembler = FrameAssembler()
        assembler.feed(b"\x00\x11", 1000.0)
        output = assembler.feed(SAMPLE_1, 1010.0)
        self.assertEqual(len(output.frames), 1)
        self.assertEqual(assembler.noise_bytes, 2)

    def test_reset_clears_partial_state(self) -> None:
        assembler = FrameAssembler()
        assembler.feed(SAMPLE_1[:36], 1000.0)
        assembler.reset()
        self.assertEqual(assembler.buffered_bytes, 0)
        output = assembler.feed(SAMPLE_1, 1001.0)
        self.assertEqual(len(output.frames), 1)


class SequenceTest(unittest.TestCase):
    def test_duplicate_and_wrap(self) -> None:
        tracker = SequenceTracker()
        self.assertEqual(tracker.classify(65535), "new")
        self.assertEqual(tracker.classify(65535), "duplicate")
        self.assertEqual(tracker.classify(0), "new")
        self.assertEqual(tracker.classify(1), "new")
        self.assertEqual(tracker.classify(0), "stale")

    def test_stale_frame_does_not_move_tracker_backwards(self) -> None:
        tracker = SequenceTracker()
        self.assertEqual(tracker.classify(1000), "new")
        self.assertEqual(tracker.classify(999), "stale")
        self.assertEqual(tracker.last, 1000)


if __name__ == "__main__":
    unittest.main()
