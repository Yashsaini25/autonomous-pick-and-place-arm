"""Regression checks for freshness when an independent pose receiver is reused."""

from pathlib import Path
import sys
from threading import Timer
import unittest

from gz.msgs.pose_v_pb2 import Pose_V

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))
from world_pose_reader import PersistentWorldPoses


class Transport:
    def subscribe(self, kind, name, callback):
        self.callback = callback
        return True

    def unsubscribe(self, name):
        self.closed = name

    def publish(self, sequence, *names):
        message = Pose_V()
        message.header.stamp.nsec = sequence
        for name in names:
            pose = message.pose.add()
            pose.name = name
            pose.id = 17
            pose.position.x = sequence
        self.callback(message)


class PersistentPoseReaderTest(unittest.TestCase):
    def setUp(self):
        self.transport = Transport()
        self.reader = PersistentWorldPoses(self.transport)
        self.addCleanup(self.reader.__exit__, None, None, None)

    def test_new_request_uses_advancing_frame(self):
        self.transport.publish(1, "cylinder")
        timer = Timer(.03, self.transport.publish, (2, "cylinder"))
        timer.start()
        self.addCleanup(timer.join)
        self.assertEqual(self.reader.read({"cylinder"}, timeout=.5)["cylinder"].position.x, 2)

    def test_old_complete_frame_cannot_satisfy_new_request(self):
        self.transport.publish(1, "cylinder")
        timer = Timer(.005, self.transport.publish, (1, "cylinder"))
        timer.start()
        self.addCleanup(timer.join)
        with self.assertRaisesRegex(TimeoutError, "advancing"):
            self.reader.read({"cylinder"}, timeout=.02)

    def test_missing_expected_model_fails(self):
        timer = Timer(.005, self.transport.publish, (1, "unrelated"))
        timer.start()
        self.addCleanup(timer.join)
        with self.assertRaises(TimeoutError):
            self.reader.read({"cylinder"}, timeout=.02)

    def test_regression_remains_latched_after_new_frame(self):
        self.transport.publish(2, "cylinder")
        self.transport.publish(1, "cylinder")
        self.transport.publish(3, "cylinder")
        with self.assertRaisesRegex(RuntimeError, "regressed"):
            self.reader.read({"cylinder"})

    def test_duplicate_names_are_rejected(self):
        timer = Timer(.005, self.transport.publish, (1, "cylinder", "cylinder"))
        timer.start()
        self.addCleanup(timer.join)
        with self.assertRaisesRegex(RuntimeError, "Duplicate"):
            self.reader.read({"cylinder"}, timeout=.2)


if __name__ == "__main__":
    unittest.main()
