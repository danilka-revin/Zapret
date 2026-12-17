"""Own one Kinect publisher while the manually started kiosk server is alive.

The publisher is a separate process: it may crash or be temporarily unable to
open the selected USB camera. Never substitute demo frames. The wrapper uses a
cross-process flock so a systemd service and a manual launch cannot both open
the device. Systemd installations manage the publisher with their own unit.
"""
from __future__ import annotations

import logging
import os
import signal
import subprocess
import threading
from pathlib import Path

log = logging.getLogger(__name__)


class KinectSupervisor:
    def __init__(self, root: Path, port: int, *, retry_s: float = 10.0):
        self.root = Path(root)
        self.port = port
        self.retry_s = retry_s
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.child: subprocess.Popen | None = None
        self.thread = threading.Thread(target=self._run, name="kinect-supervisor", daemon=True)

    def start(self):
        self.thread.start()
        return self

    def _run(self):
        var = Path(os.environ.get("RC_VAR_DIR") or self.root / "var")
        if not var.is_absolute():
            var = self.root / var
        try:
            var.mkdir(parents=True, exist_ok=True)
            with (var / "kinect-depth.log").open("ab", buffering=0) as output:
                while not self.stop_event.is_set():
                    env = os.environ.copy()
                    env["RC_KINECT_TARGET_PORT"] = str(self.port)
                    try:
                        with self.lock:
                            if self.stop_event.is_set():
                                break
                            self.child = subprocess.Popen(
                                ["bash", str(self.root / "scripts/kinect_depth.sh"),
                                 "--foreground", "--replace-legacy"],
                                cwd=self.root, env=env, stdout=output, stderr=output,
                                stdin=subprocess.DEVNULL, start_new_session=True)
                            child = self.child
                        child.wait()
                    except OSError as exc:
                        log.warning("Kinect: не удалось запустить публикатор: %s", exc)
                    finally:
                        with self.lock:
                            self.child = None
                    if self.stop_event.wait(self.retry_s):
                        break
        except OSError as exc:
            log.warning("Kinect: не удалось открыть журнал: %s", exc)

    def stop(self):
        self.stop_event.set()
        with self.lock:
            child = self.child
            if child is not None and child.poll() is None:
                try:
                    os.killpg(child.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
        if child is not None:
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(child.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                child.wait(timeout=3)
        if self.thread.is_alive() and self.thread is not threading.current_thread():
            self.thread.join(timeout=4)
