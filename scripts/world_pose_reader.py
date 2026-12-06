"""Keep one Gazebo world-pose subscription for fresh independent readbacks."""

from threading import Condition
import time


class PersistentWorldPoses:
    TOPIC = "/world/empty/pose/info"

    def __init__(self, transport):
        from gz.msgs.pose_v_pb2 import Pose_V

        self.transport = transport
        self._condition = Condition()
        self._latest = None
        self._error = None
        self._request_stamp = -1
        if not transport.subscribe(Pose_V, self.TOPIC, self._receive):
            raise RuntimeError("Gazebo world pose subscription failed")

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.transport.unsubscribe(self.TOPIC)

    def _receive(self, message):
        arrived = time.monotonic_ns()
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nsec
        with self._condition:
            if self._latest and stamp < self._latest[0]:
                self._error = "Gazebo world pose stream regressed"
                self._condition.notify_all()
                return
            if self._latest is None or stamp > self._latest[0]:
                self._latest = (stamp, arrived, message)
                self._condition.notify_all()

    def read(self, names, *, timeout=20.0):
        requested = time.monotonic_ns()
        deadline = time.monotonic() + timeout
        with self._condition:
            while True:
                if self._error is not None:
                    raise RuntimeError(self._error)
                if self._latest is not None:
                    stamp, arrived, message = self._latest
                    if (stamp > self._request_stamp and arrived >= requested and
                            time.monotonic_ns() - arrived <= 100_000_000):
                        poses = {}
                        for pose in message.pose:
                            if pose.name not in names:
                                continue
                            if pose.name in poses:
                                raise RuntimeError(f"Duplicate Gazebo pose for {pose.name}")
                            poses[pose.name] = pose
                        if poses.keys() == names:
                            self._request_stamp = stamp
                            return poses
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("Fresh advancing Gazebo world poses were unavailable")
                self._condition.wait(remaining)
