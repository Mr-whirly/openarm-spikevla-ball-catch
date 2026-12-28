"""Offline scope tests for the local workbench bridge."""
from pathlib import Path
import sys
import unittest
ROOT=Path(__file__).resolve().parents[1]; sys.path.insert(0,str(ROOT/'scripts'))
from jetson_single_control import JetsonSingleJointControl, RIGHT_J7
class BridgeScope(unittest.TestCase):
    def test_idle_is_remote_and_j7_only(self):
        c=JetsonSingleJointControl(lambda: ({},{})); s=c.snapshot()
        self.assertTrue(s['remote']); self.assertEqual(s['allowed_indices'],[RIGHT_J7]); self.assertIsNone(s['mode'])
    def test_wrong_joint_is_not_allowed_by_ui_bridge(self):
        c=JetsonSingleJointControl(lambda: ({},{}));
        with self.assertRaises(ValueError): c.command('joint',{'index':12,'rad':0,'revision':1},'x'*36)
if __name__=='__main__': unittest.main()
