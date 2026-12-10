# SPDX-License-Identifier: Apache-2.0
"""Offline protocol checks; these tests never open hardware connections."""
import binascii
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools/omnihand-toolbox'))
import protocol

class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.profile = protocol.ProtocolProfile()

    def test_crc_reference_vectors(self):
        self.assertEqual(protocol.crc16_ccitt_false(b'123456789'), 0x31C3)
        self.assertEqual(protocol.crc16_modbus(b'123456789'), 0x4B37)

    def test_documented_queries(self):
        for cmd, crc in ((0x02, '96 02'), (0x09, 'FD B3'), (0x33, 'E4 24'), (0xCD, '35 2A')):
            with self.subTest(cmd=cmd):
                frame = protocol.pack_serial_frame(1, cmd, b'', self.profile)
                self.assertEqual(frame, bytes.fromhex(f'EE AA 01 00 01 {cmd:02X} {crc}'))
                self.assertEqual(int.from_bytes(frame[-2:], 'little'), binascii.crc_hqx(frame[:-2], 0))

    def test_stream_fragments_and_coalesced_frames(self):
        first = bytes.fromhex('EE AA 01 00 01 09 FD B3')
        second = bytes.fromhex('EE AA 01 00 01 02 96 02')
        buf = bytearray(b'noise' + first[:6])
        self.assertIsNone(protocol.try_unpack_serial_frame(buf))
        buf.extend(first[6:] + second)
        self.assertEqual(protocol.try_unpack_serial_frame(buf), (1, 9, b''))
        self.assertEqual(protocol.try_unpack_serial_frame(buf), (1, 2, b''))
        self.assertFalse(buf)

    def test_corrupt_frame_does_not_hide_following_valid_frame(self):
        buf = bytearray.fromhex('EE AA 01 00 01 09 FD B2 EE AA 01 00 01 02 96 02')
        self.assertIsNone(protocol.try_unpack_serial_frame(buf))
        self.assertEqual(protocol.try_unpack_serial_frame(buf), (1, 2, b''))

    def test_signed_speed_and_mixed_feedback(self):
        speeds = [-32768, -1000, -1, 0, 1, 1000, 32767, -42, 42, 5]
        raw = [100, -100, 0, 1000, -1000, 1, -1, 2047, -2047, 123]
        reply = protocol.parse_cmd_reply(0x3D, struct.pack('<20h', *(speeds+raw)), self.profile)
        self.assertEqual(reply['all_speed_step_s'], speeds)
        self.assertEqual(reply['all_current'], raw)
        self.assertEqual(reply['all_speed_unit'], 'step/s')

    def test_oversized_application_payload_is_rejected(self):
        with self.assertRaises(ValueError):
            protocol.pack_serial_frame(1, 9, bytes(self.profile.max_payload), self.profile)

if __name__ == '__main__':
    unittest.main()
