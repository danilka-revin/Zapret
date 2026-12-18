"""Parallel sensor streams over real PTYs and HTTP, without robot hardware."""
import json
import os
import pty
import subprocess
import sys
import threading
import time
import urllib.request
from pathlib import Path

import pytest
from werkzeug.serving import make_server

from robot_control.lidar import LidarManager
from robot_control.sensor_module import SensorModule
from test_lidar_serial import encode_lds01_packet, wait_for
from test_sensor_module import telemetry

ROOT = Path(__file__).resolve().parent.parent


@pytest.mark.skipif(not hasattr(os, 'openpty'), reason='requires POSIX PTY')
def test_three_sensor_streams_remain_independent_over_real_io(kiosk_client, monkeypatch):
    lidar_master, lidar_slave = pty.openpty()
    sensor_master, sensor_slave = pty.openpty()
    os.set_blocking(lidar_master, False)
    os.set_blocking(sensor_master, False)
    monkeypatch.setenv('RC_LIDAR_PORT', os.ttyname(lidar_slave))
    monkeypatch.setenv('RC_LIDAR_SOURCE', 'serial')
    monkeypatch.setenv('RC_LIDAR_AUTOPROBE', '0')
    monkeypatch.setenv('RC_LIDAR_PEER_URLS', '')
    previous = LidarManager._instance
    manager = LidarManager()
    LidarManager._instance = manager
    sensor = SensorModule(os.ttyname(sensor_slave))
    kiosk_client.application.extensions['rc_sensor_module'] = sensor
    stop = threading.Event()
    def feed():
        count = 0
        last_sensor = 0.0
        while not stop.is_set():
            try:
                os.write(lidar_master, encode_lds01_packet(count % 60, 1.5))
                count += 1
                now = time.monotonic()
                if now - last_sensor >= 0.12:
                    os.write(sensor_master, (telemetry(hdg=34000, link=1) + '\r\n').encode())
                    last_sensor = now
            except (OSError, BlockingIOError):
                pass
            stop.wait(0.002)

    board = threading.Thread(target=feed, daemon=True)
    board.start()
    sensor.start()
    worker = threading.Thread(target=manager._serial_worker, daemon=True)
    worker.start()
    server = make_server('127.0.0.1', 0, kiosk_client.application, threaded=True)
    http = threading.Thread(target=server.serve_forever, daemon=True)
    http.start()
    base = f'http://127.0.0.1:{server.server_port}'
    def get(path):
        with urllib.request.urlopen(base + path, timeout=3) as response:
            return json.load(response)
    try:
        result = subprocess.run([sys.executable, str(ROOT / 'scripts/kinect_depth_publisher.py'),
                                 '--source', 'demo', '--once', '--url', base + '/api/kinect/depth'],
                                capture_output=True, text=True, timeout=15)
        assert result.returncode == 0, result.stderr
        assert wait_for(lambda: bool(manager.get_scan()) and sensor.state()['ok'], timeout=10)
        depth = get('/api/kinect/status')
        assert depth['frames'] == 1 and depth['captureSource'] == 'demo'
        module = get('/api/sensor_module')['data']
        assert module['ok'] and module['heading'] == 340.0
        scan = get('/api/lidar')
        assert scan['connected'] and not scan.get('demo', False)
        assert len(manager.get_scan()) >= 20
        assert os.ttyname(lidar_slave) != os.ttyname(sensor_slave)
    finally:
        server.shutdown()
        http.join(timeout=5)
        manager.stop()
        worker.join(timeout=4)
        sensor.stop()
        stop.set()
        board.join(timeout=3)
        LidarManager._instance = previous
        for fd in (lidar_master, lidar_slave, sensor_master, sensor_slave):
            os.close(fd)
