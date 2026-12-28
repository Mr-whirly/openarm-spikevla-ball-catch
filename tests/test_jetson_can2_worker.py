"""Offline protocol and scope tests for the Jetson can2 pilot."""
import importlib.util
from pathlib import Path
import struct
import unittest

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('worker',ROOT/'scripts/jetson_can2_worker.py')
w=importlib.util.module_from_spec(spec); spec.loader.exec_module(w)

class WorkerScope(unittest.TestCase):
    def test_only_j7_scope(self):
        self.assertEqual(w.MOTOR,7)
        self.assertLessEqual(w.MAX_DELTA,.03)
        self.assertEqual(len(w.LIMITS),8)
    def test_mit_packet_is_eight_bytes(self):
        p=w.mit(-.02)
        self.assertEqual(len(p),8)
        self.assertNotEqual(p,bytes(8))
    def test_frame_fd_id(self):
        raw=w.frame(0x7ff,bytes(8))
        self.assertEqual(len(raw),72)
        self.assertEqual(struct.unpack_from('=IBB',raw),(0x7ff,8,1))
    def test_decode_range(self):
        d=bytes.fromhex('07 80 00 80 00 80 20 20')
        x=w.decode(7,d)
        self.assertEqual(x['code'],0)
        self.assertAlmostEqual(x['q'],0,places=3)
    def test_bad_motor_rejected(self):
        with self.assertRaises(RuntimeError): w.decode(7,bytes.fromhex('08 00 00 00 00 00 00 00'))

if __name__=='__main__': unittest.main()
