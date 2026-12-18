"""Kinect publisher lifecycle and exclusive ownership without hardware."""
from __future__ import annotations

import os
import subprocess
import sys
import time
from pathlib import Path

import pytest

from robot_control.kinect_supervisor import KinectSupervisor

ROOT = Path(__file__).resolve().parents[1]


def wait_for(predicate, timeout=5):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return bool(predicate())


def test_supervisor_retries_crash_stops_child_and_starts_again(tmp_path, monkeypatch):
    monkeypatch.setenv('RC_VAR_DIR', str(tmp_path / 'var'))
    script = tmp_path / 'scripts/kinect_depth.sh'
    script.parent.mkdir()
    script.write_text('''#!/bin/bash
printf '%s %s\\n' "$$" "$RC_KINECT_TARGET_PORT" >> "$PWD/starts"
if [[ ! -f "$PWD/crashed" ]]; then touch "$PWD/crashed"; exit 1; fi
exec sleep 60
''')
    starts = tmp_path / 'starts'
    supervisor = KinectSupervisor(tmp_path, 18090, retry_s=0.05).start()
    try:
        assert wait_for(lambda: starts.exists() and len(starts.read_text().splitlines()) >= 2)
        lines = starts.read_text().splitlines()
        assert lines[0].endswith(' 18090') and lines[1].endswith(' 18090')
        assert lines[0].split()[0] != lines[1].split()[0]
    finally:
        supervisor.stop()
    assert not supervisor.thread.is_alive()
    count = len(starts.read_text().splitlines())
    time.sleep(0.15)
    assert len(starts.read_text().splitlines()) == count
    second = KinectSupervisor(tmp_path, 18090, retry_s=0.05).start()
    try:
        assert wait_for(lambda: len(starts.read_text().splitlines()) > count)
    finally:
        second.stop()


@pytest.mark.skipif(os.name != 'posix', reason='requires flock and POSIX processes')
def test_wrapper_excludes_second_publisher_and_releases_lock(tmp_path, monkeypatch):
    scripts = tmp_path / 'scripts'
    scripts.mkdir()
    script = scripts / 'kinect_depth.sh'
    script.write_text((ROOT / 'scripts/kinect_depth.sh').read_text())
    python = tmp_path / '.venv/bin/python'
    python.parent.mkdir(parents=True)
    python.write_text('''#!/bin/bash
if [[ "$1" == "-c" && "$2" == *"import json"* ]]; then exec "$REAL_PY" "$@"; fi
if [[ "$1" == "-c" ]]; then exit 0; fi
if [[ " $* " == *" --list-backends "* ]]; then echo '{"installed":["freenect"]}'; exit 0; fi
printf '%s PORT=%s\\n' "$*" "$RC_KINECT_PORT" >> "$TEST_ROOT/launches"
exec sleep 60
''')
    python.chmod(0o755)
    env = os.environ.copy()
    env.update(RC_KINECT_PORT='usb:1-2', RC_VAR_DIR=str(tmp_path / 'var'),
               RC_KINECT_TARGET_PORT='18090', REAL_PY=sys.executable, TEST_ROOT=str(tmp_path))
    env.pop('RC_KINECT_PUBLISHER_AUTOSTART', None)
    # Saved selection wins over a stale value inherited from the kiosk.
    ports = tmp_path / 'ports.env'
    ports.write_text('RC_KINECT_PORT=usb:1-9\n')
    env['RC_DEVICE_PORTS_FILE'] = str(ports)
    env['RC_KINECT_PORT'] = 'usb:1-2'
    first = subprocess.Popen(['bash', str(script), '--foreground'], cwd=tmp_path, env=env,
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    launches = tmp_path / 'launches'
    try:
        assert wait_for(lambda: launches.exists() and launches.read_text())
        second = subprocess.run(['bash', str(script), '--foreground'], cwd=tmp_path, env=env,
                                capture_output=True, text=True, timeout=10)
        assert second.returncode == 0
        assert 'уже занят' in second.stdout
        assert len(launches.read_text().splitlines()) == 1
        assert '--url http://127.0.0.1:18090/api/kinect/depth' in launches.read_text()
        assert 'PORT=usb:1-9' in launches.read_text()
    finally:
        first.terminate()
        first.communicate(timeout=10)
    third = subprocess.Popen(['bash', str(script), '--foreground'], cwd=tmp_path, env=env,
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        assert wait_for(lambda: len(launches.read_text().splitlines()) == 2)
    finally:
        third.terminate()
        third.communicate(timeout=10)


def test_systemd_kinect_follows_both_server_restarts():
    publisher = (ROOT / 'scripts/robot-kinect-depth.service').read_text()
    kiosk = (ROOT / 'scripts/robot-kiosk.service').read_text()
    assert 'PartOf=robot-kiosk.service robot-control.service' in publisher
    assert 'Restart=always' in publisher and 'RestartPreventExitStatus=3' in publisher
    assert 'Wants=network-online.target robot-ros2-setup.service robot-kinect-depth.service' in kiosk
    # Atomic replacement of project .env needs its parent writable, and a
    # project under /home must remain visible to the systemd service.
    assert 'ReadWritePaths=/opt/robot-control' in kiosk
    assert 'ProtectHome=read-only' in kiosk


def test_kiosk_starts_kinect_supervisor_even_with_systemd_environment(monkeypatch):
    import robot_control.kiosk_app as kiosk
    import robot_control.kinect_supervisor as ks
    calls = []
    class FakeSupervisor:
        def __init__(self, root, port):
            calls.append(port)
        def start(self):
            return self
        def stop(self):
            calls.append('stop')
    monkeypatch.setattr(ks, 'KinectSupervisor', FakeSupervisor)
    monkeypatch.setattr(kiosk, '_kinect_supervisor', None)
    monkeypatch.setenv('INVOCATION_ID', 'user-session-not-kinect-service')
    monkeypatch.delenv('RC_KINECT_PUBLISHER_AUTOSTART', raising=False)
    assert kiosk.start_kinect_supervisor(8090) is kiosk.start_kinect_supervisor(8090)
    assert calls == [8090]
    kiosk.stop_kinect_supervisor()
    assert calls == [8090, 'stop']
