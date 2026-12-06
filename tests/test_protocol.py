"""Checks the winch protocol against the worked examples in the manufacturer's manual."""

import os
import struct
import sys
import types
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
sys.modules.setdefault("serial", types.ModuleType("serial"))  # not needed for protocol tests

import winch_bridge as b  # noqa: E402


def hx(text):
    return bytes.fromhex(text)


class CommandFrames(unittest.TestCase):
    def test_manual_examples(self):
        self.assertEqual(b.cmd_byte(b.REG_STOP, 0), hx("EB 01 27 75 00 70 97"))
        self.assertEqual(b.cmd_byte(b.REG_RAISE_FULL, 0xFF), hx("EB 01 27 78 FF A0 D3"))
        self.assertEqual(b.cmd_byte(b.REG_LOWER_BOTTOM, 0xFF), hx("EB 01 27 76 FF C0 D7"))
        self.assertEqual(b.cmd_byte(b.REG_COMM_MODE, 1), hx("EB 01 27 7D 01 70 51"))
        self.assertEqual(b.cmd_byte(b.REG_COMM_MODE, 0), hx("EB 01 27 7D 00 B0 90"))

    def test_length_command(self):
        frame = b.cmd_len(b.REG_LOWER_LEN, 1.0)
        self.assertEqual(frame[:6], hx("EB 01 27 82 00 64"))
        self.assertEqual(b.crc16(frame[:6]), (frame[6] << 8) | frame[7])


class Parser(unittest.TestCase):
    def test_manual_replies(self):
        parser = b.FrameParser()
        for reply in ("EB 01 01 27 75 00 A7 BD", "EB 01 01 27 78 FF 77 F9", "EB 01 01 27 7D 01 A7 7B"):
            self.assertEqual(len(parser.push(hx(reply))), 1, reply)

    def test_telemetry_with_stuffing_split_across_reads(self):
        data = struct.pack(">IIIBBBhhhhhhHhhhhhhhB", 3600, 86400, 10000, 5, 0xEB, 0, 2460, 180, 300, 1200, 0, 150,
                           (1 << 12) | 1240, 0, 0, 0, 0, 0, 0, 0, 0)
        body = bytes([0xEB, 0x03, 0x01, 0x75, 0x30, 21, len(data)]) + data
        wire = b.finalize(body)
        self.assertGreater(len(wire), len(body) + 2)  # the 0xEB in the data was stuffed
        parser = b.FrameParser()
        frames = parser.push(b"\x12\x34" + wire[:10]) + parser.push(wire[10:])
        self.assertEqual(len(frames), 1)
        frame = frames[0]
        self.assertEqual(frame[19], 5)       # winch status: lowering
        self.assertEqual(frame[20], 0xEB)    # unstuffed back
        self.assertEqual(struct.unpack(">h", frame[32:34])[0], 150)

    def test_bad_crc_rejected(self):
        parser = b.FrameParser()
        self.assertEqual(parser.push(hx("EB 01 01 27 75 00 A7 BE")), [])


if __name__ == "__main__":
    unittest.main()
