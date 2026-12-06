"""Fresh Gazebo scene snapshots from one independent transport process."""

import json
from pathlib import Path
import select
import subprocess
import sys
import threading


class PersistentSceneReader:
    """Serialize requests and fail closed if the independent endpoint fails."""

    def __init__(self, *, timeout=6.0):
        self.timeout = timeout
        self._client = None
        self._lock = threading.Lock()
        self._sequence = 0
        self._closed = False

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        with self._lock:
            self._close_client()

    def _close_client(self):
        self._closed = True
        if self._client is not None:
            self._client.stdin.close()
            try:
                self._client.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self._client.kill()
                self._client.wait(timeout=1)
            self._client.stdout.close()
            self._client = None

    def models(self):
        with self._lock:
            if self._closed:
                raise RuntimeError("Independent Gazebo scene reader is closed")
            try:
                if self._client is None:
                    self._client = subprocess.Popen(
                        [sys.executable, str(Path(__file__).resolve())],
                        stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0,
                    )
                self._sequence += 1
                self._client.stdin.write(f"{self._sequence}\n".encode())
                if not select.select([self._client.stdout], [], [], self.timeout)[0]:
                    raise TimeoutError("Independent Gazebo scene request exceeded its deadline")
                # The worker writes each JSON envelope atomically within PIPE_BUF.
                raw = self._client.stdout.read(4096)
                if not raw.endswith(b"\n"):
                    raise ValueError("Incomplete scene response")
                reply = json.loads(raw)
                if not isinstance(reply, dict) or reply.get("sequence") != self._sequence:
                    raise ValueError("Scene response does not match its request")
                if not reply.get("ok"):
                    raise ValueError(reply.get("error", "Gazebo did not answer"))
                names = reply.get("models")
                if (not isinstance(names, list) or not all(isinstance(name, str) for name in names)
                        or len(set(names)) != len(names)
                        or not {"robotic_arm", "ground_plane"}.issubset(names)):
                    raise ValueError("Scene response has duplicate or missing model names")
                return set(names)
            except (OSError, ValueError) as error:
                self._close_client()
                raise RuntimeError(f"Independent Gazebo scene readback failed: {error}") from error


def serve():
    from gz.transport import Node
    from sim_probe import gazebo_scene

    node = Node()
    for raw in sys.stdin:
        sequence = int(raw)
        try:
            scene = gazebo_scene(node)
            reply = dict(sequence=sequence, ok=True, models=[model.name for model in scene.model])
        except RuntimeError as error:
            reply = dict(sequence=sequence, ok=False, error=str(error))
        payload = json.dumps(reply, ensure_ascii=True).encode() + b"\n"
        if len(payload) > 4096:
            payload = json.dumps(dict(sequence=sequence, ok=False,
                                      error="Scene response exceeds the diagnostic limit")).encode() + b"\n"
        sys.stdout.buffer.write(payload)
        sys.stdout.buffer.flush()


if __name__ == "__main__":
    serve()
