"""The recorder must distinguish transmitted commands from actual feedback."""
import importlib.util
from pathlib import Path
import unittest

SPEC = importlib.util.spec_from_file_location(
    "recorder", Path(__file__).resolve().parents[1] / "record-feetech.py")
recorder = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(recorder)


def packet(device, code, params):
    body = bytes([device, len(params) + 2, code]) + bytes(params)
    return b"\xff\xff" + body + bytes([~sum(body) & 255])


class RecorderTest(unittest.TestCase):
    def setUp(self):
        self.events = []
        self.bus = recorder.BusRecorder(self.events.append)

    def test_split_frames_bad_checksum_and_sync_write(self):
        command = packet(254, 0x83, [42, 2, 13, 0, 8, 34, 0x64, 0x80])
        self.bus.feed("tx", b"noise" + command[:-1] + b"\x00", 1)
        self.bus.feed("tx", command[:5], 2)
        self.bus.feed("tx", command[5:], 3)
        snap = self.bus.snapshot(3)
        self.assertEqual(snap[13]["commanded"]["goal42"], 2048)
        self.assertEqual(snap[34]["commanded"]["goal42"], -100)
        self.assertNotIn("position56", snap[13]["observed"])

    def test_offset_command_never_fabricates_a_measured_position(self):
        request = packet(13, 2, [56, 2])
        self.bus.feed("tx", request, 1)
        self.bus.feed("rx", packet(13, 0, [1, 0x84]), 1.01)
        self.bus.feed("tx", packet(13, 3, [31, 0x45, 0x85]), 2)
        snap = self.bus.snapshot(2.1)[13]
        self.assertEqual(snap["observed"]["position56"], -1025)
        self.assertEqual(snap["commanded"]["offset31"], -1349)
        self.assertAlmostEqual(snap["age_ms"]["position56"], 1090)

    def test_feedback_includes_goal67_and_fault_does_not_replace_good_sample(self):
        raw = bytearray(15)
        raw[0:2] = (0x8800).to_bytes(2, "little")
        raw[11:13] = (2048).to_bytes(2, "little")
        for status, ticks, at in [(0, -2048, 1), (2, 17, 2)]:
            if status:
                raw[0:2] = ticks.to_bytes(2, "little")
            self.bus.feed("tx", packet(34, 2, [56, 15]), at)
            self.bus.feed("rx", packet(34, status, raw), at + .01)
        snap = self.bus.snapshot(2.1)[34]
        self.assertEqual(snap["observed"]["position56"], -2048)
        self.assertEqual(snap["observed"]["goal67"], 2048)
        self.assertEqual(snap["status"], 2)
        self.assertEqual(self.events[-1]["raw_hex"], bytes(raw).hex())

    def test_echo_is_not_a_reply_and_deferred_write_is_not_a_live_command(self):
        request = packet(33, 2, [31, 2])
        self.bus.feed("tx", request, 1)
        self.bus.feed("rx", request, 1.01)
        self.assertFalse(self.bus.snapshot(1.02)[33]["observed"])
        self.bus.feed("rx", packet(33, 0, [100, 128]), 1.03)
        self.bus.feed("tx", packet(33, 4, [42, 0, 8]), 2)
        self.assertNotIn("goal42", self.bus.snapshot(2)[33]["commanded"])
        self.assertEqual(self.events[-1]["kind"], "queued_write")

    def test_strace_partial_writes_and_unfinished_reads(self):
        parser = recorder.TraceParser()
        self.assertIsNone(parser.parse('125 10.0 read(7, <unfinished ...>'))
        result = parser.parse('125 10.1 <... read resumed>"\\xff\\x01", 2) = 2')
        self.assertEqual(result, ("rx", b"\xff\x01", 10.1))
        result = parser.parse('125 10.2 write(7, "\\xff\\xff\\x0d", 3) = 2')
        self.assertEqual(result, ("tx", b"\xff\xff", 10.2))
        self.assertIsNone(parser.parse('125 10.3 read(7, 0xffff, 2) = -1 EAGAIN'))


if __name__ == "__main__":
    unittest.main()
