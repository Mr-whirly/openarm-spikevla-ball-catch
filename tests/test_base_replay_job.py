import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from base_replay_job import BaseReplayJob


class BaseReplayJobTest(unittest.TestCase):
    def test_session_discovery_and_one_running_job(self):
        with tempfile.TemporaryDirectory() as root:
            job = BaseReplayJob(Path(root))
            raw = Path(root, "data/raw")
            episode = raw / "throw-01"
            episode.mkdir(parents=True)
            (episode / "rig.json").touch()
            self.assertEqual(job.snapshot()["sessions"], [])
            (episode / "pairs.jsonl").touch()
            (raw / "linked").symlink_to(episode, target_is_directory=True)
            self.assertEqual(job.snapshot()["sessions"], ["throw-01"])
            with self.assertRaises(ValueError):
                job.start("../throw-01")
            with patch("base_replay_job.threading.Thread") as thread:
                job.start("throw-01")
                repeated = job.start("throw-01")
                self.assertEqual(repeated["session"], "throw-01")
                self.assertEqual(repeated["status"], "running")
                thread.return_value.start.assert_called_once()
