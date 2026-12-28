"""Offline protocol checks: no sockets, hardware, sudo or CAN frames."""
import importlib.util
from pathlib import Path
import struct
import unittest

spec = importlib.util.spec_from_file_location("read_motor_status", Path(__file__).resolve().parents[1] / "scripts/read_motor_status.py")
reader = importlib.util.module_from_spec(spec)
spec.loader.exec_module(reader)


class ReadOnlyProtocol(unittest.TestCase):
    def test_status_request_matches_official_wire_format(self):
        self.assertEqual(reader.payload(1), bytes.fromhex("0100cc0000000000"))
        self.assertEqual(reader.payload(8), bytes.fromhex("0800cc0000000000"))
        frame = reader.packet(reader.payload(1), True)
        self.assertEqual(len(frame), 72)
        can_id, length, flags = struct.unpack_from("=IBB", frame)
        self.assertEqual((can_id, length, flags), (0x7FF, 8, 1))

    def test_no_motor_control_command_can_pass_transmit_guard(self):
        forbidden = [bytes.fromhex(s) for s in (
            "fffffffffffffffc", "fffffffffffffffd", "fffffffffffffffe",
            "0000000000000000", "0100550700000000", "0100aa0100000000")]
        for data in forbidden:
            for fd in (False, True):
                with self.subTest(data=data.hex(), fd=fd):
                    with self.assertRaises(ValueError):
                        reader.packet(data, fd)

    def test_id_and_parameter_ranges_are_bounded(self):
        for motor_id in (0, 9, 255, 256, -1, True):
            with self.assertRaises(ValueError):
                reader.payload(motor_id)
        for rid in (0, 10, 50, 55, 80, 255):
            with self.assertRaises(ValueError):
                reader.payload(1, rid)
        self.assertEqual(reader.payload(1, 35), bytes.fromhex("0100332300000000"))

    def test_each_allowed_frame_is_a_read_to_config_id(self):
        for motor_id in range(1, 9):
            for rid in (None, *reader.RIDS):
                data = reader.payload(motor_id, rid)
                self.assertIn(data[2], (0xCC, 0x33))
                self.assertEqual(data[4:], bytes(4))
                for fd in (False, True):
                    self.assertEqual(struct.unpack_from("=I", reader.packet(data, fd))[0], 0x7FF)


if __name__ == "__main__":
    unittest.main()
