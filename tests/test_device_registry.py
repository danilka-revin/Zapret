"""Device registry tests: synthetic sysfs, untrusted hints and onboard API.

No physical devices are opened by the registry. PTY/Chromium tests elsewhere
exercise the live wheel owner; these tests cannot validate physical wiring.
"""
from __future__ import annotations

import copy
import io
import json
import os
import stat
import threading
from pathlib import Path
from urllib.parse import urlsplit

import pytest
from flask import Flask

from conftest import login
from robot_control import map_peer
from robot_control.device_registry import DeviceRegistry, UsbTopology, _resolve_identity


def node(path, kind, *, interface='1.0', index='', aliases=()):
    return {'path': path, 'kind': kind, 'aliases': list(aliases),
            'interface': interface, 'index': index, 'name': ''}


def usb(topology, vidpid, serial='', nodes=(), *, printer=False, product='USB device'):
    return {'topology': topology, 'vidPid': vidpid, 'serial': serial,
            'manufacturer': 'Maker', 'product': product, 'class': '00', 'interfaces': ['07'] if printer else [],
            'busPath': '', 'nodes': list(nodes), 'connection': 'через хаб · 1-2', 'parent': '1-2',
            'isHub': False, 'printerClass': printer}


class MutableTopology:
    def __init__(self, devices):
        self.devices = devices
        self.calls = 0

    def collect(self):
        self.calls += 1
        return {'available': True, 'devices': copy.deepcopy(self.devices), 'collectedAt': 1000}


@pytest.fixture
def fake_topology():
    return MutableTopology([
        usb('1-2.1', '1a86:7523', '', [node('/dev/ttyUSB0', 'serial')], product='Wheel USB'),
        usb('1-2.2', '1a86:7523', '', [node('/dev/ttyUSB1', 'serial')], product='Wheel USB'),
        usb('1-4', '046d:0843', 'CAM-123', [node('/dev/video0', 'video', index='0'),
            node('/dev/video1', 'video', index='1')], product='Camera'),
        usb('1-5', '046d:0843', 'CAM-456', [node('/dev/video2', 'video', index='0')], product='Camera'),
        usb('1-6', '045e:02ae', 'K-1', product='Kinect'),
        usb('1-7', '1234:5678', 'P-1', [node('/dev/usb/lp0', 'printer')], printer=True, product='Printer'),
    ])


def _attributes(path: Path, **values):
    path.mkdir(parents=True, exist_ok=True)
    for key, value in values.items():
        (path / key).write_text(str(value), encoding='utf-8')


def test_sysfs_maps_hub_interfaces_and_aliases_without_opening_devices(tmp_path, monkeypatch):
    root, dev = tmp_path / 'sys', tmp_path / 'dev'
    actual = root / 'devices/pci/usb1'
    hub = actual / '1-2'
    wheel = hub / '1-2.3'
    printer = actual / '1-4'
    _attributes(actual, idVendor='1d6b', idProduct='0002', bDeviceClass='09', product='Root hub')
    _attributes(hub, idVendor='1234', idProduct='5678', bDeviceClass='09', product='Powered hub')
    _attributes(wheel, idVendor='1a86', idProduct='7523', product='CH340', serial='WHEEL', busnum='1', devnum='7')
    _attributes(printer, idVendor='1111', idProduct='2222', product='Receipt printer', busnum='1', devnum='9')
    _attributes(wheel / '1-2.3:1.0', bInterfaceClass='ff')
    _attributes(printer / '1-4:1.0', bInterfaceClass='07')
    bus = root / 'bus/usb/devices'; bus.mkdir(parents=True)
    for path in (actual, hub, wheel, wheel / '1-2.3:1.0', printer, printer / '1-4:1.0'):
        (bus / path.name).symlink_to(path)
    tty = root / 'class/tty/ttyUSB0'; tty.mkdir(parents=True)
    (tty / 'device').symlink_to(wheel / '1-2.3:1.0')
    (dev / 'serial/by-path').mkdir(parents=True)
    (dev / 'ttyUSB0').touch()
    (dev / 'serial/by-path/usb-hub-port3').symlink_to(dev / 'ttyUSB0')

    import serial
    monkeypatch.setattr(serial, 'Serial', lambda *a, **kw: pytest.fail('registry must not open serial ports'))
    original = io.open
    def no_device_open(file, *args, **kwargs):
        assert not str(file).startswith(str(dev)), f'device opened: {file}'
        return original(file, *args, **kwargs)
    monkeypatch.setattr(io, 'open', no_device_open)
    result = UsbTopology(root, dev).collect()
    devices = {item['topology']: item for item in result['devices']}
    assert result['available'] is True
    assert devices['1-2.3']['connection'] == 'через Powered hub · 1-2'
    assert devices['1-2.3']['busPath'] == str(dev / 'bus/usb/001/007')
    tty_node = devices['1-2.3']['nodes'][0]
    assert tty_node['path'] == str(dev / 'ttyUSB0') and tty_node['interface'] == '1.0'
    assert tty_node['aliases'] == [str(dev / 'serial/by-path/usb-hub-port3')]
    assert devices['1-4']['printerClass'] is True
    assert devices['usb1']['isHub'] and devices['1-2']['isHub']


def test_hints_are_persisted_atomically_validated_and_never_classify(fake_topology, tmp_path, monkeypatch):
    path = tmp_path / 'data/registry.json'
    reg = DeviceRegistry(path, topology=fake_topology, clock=lambda: 1000)
    reg.set_hint('wheel_FR', '/dev/ttyUSB1')
    assert stat.S_IMODE(path.stat().st_mode) == 0o600
    assert not list(path.parent.glob('.devices-*.tmp'))
    assert reg.order_serial(['/dev/ttyUSB0', '/dev/ttyUSB1', '/dev/ttyUSB9']) == [
        '/dev/ttyUSB1', '/dev/ttyUSB0', '/dev/ttyUSB9']
    snapshot = reg.snapshot()
    assert len(snapshot['devices']) == 12
    by_id = {d['id']: d for d in snapshot['devices']}
    assert by_id['wheel_FR']['port'] is None and by_id['wheel_FR']['status'] != 'verified'
    assert by_id['wheel_FR']['hint']['port'] == '/dev/ttyUSB1'
    assert not snapshot['wheelDiscovery']['ready']
    reloaded = DeviceRegistry(path, topology=fake_topology)
    assert reloaded.records()[0]['wheel_FR']['port'] == '/dev/ttyUSB1'
    for role, value in [('wheel_FL', '/dev/ttyUSB0;touch /tmp/x'), ('wheel_FL', '/etc/passwd'),
                        ('camera_FL', '/dev/ttyUSB0'), ('bms', '/dev/../etc/passwd'),
                        ('sensors', '/dev/ttyUSB0'), ('printer', '/dev/ttyUSB0\n')]:
        with pytest.raises(ValueError):
            reg.set_hint(role, value)
    before = path.read_bytes()
    monkeypatch.setattr(os, 'replace', lambda *a: (_ for _ in ()).throw(OSError('disk full')))
    with pytest.raises(OSError):
        reg.set_hint('wheel_RR', '/dev/ttyUSB0')
    assert path.read_bytes() == before and 'wheel_RR' not in reg.records()[0]
    assert not list(path.parent.glob('.devices-*.tmp'))


def test_camera_identity_rechecks_renumber_swap_duplicates_and_visual_confirmation(fake_topology, tmp_path):
    reg = DeviceRegistry(tmp_path / 'registry.json', topology=fake_topology, clock=lambda: 1000)
    reg.set_hint('camera_FL', '/dev/video0')
    assert reg.camera_target('front_left', '/dev/video9') == '/dev/video0'
    # A guessed/default second role cannot steal this camera's second V4L2 node.
    assert reg.camera_target('rear_left', '/dev/video1') == ''
    with pytest.raises(ValueError, match='уже указана'):
        reg.set_hint('camera_FR', '/dev/video1')
    with pytest.raises(ValueError, match='камер'):
        reg.confirm_camera('camera_FL', [])
    camera = {'id': 0, 'device': '/dev/video9', 'openedPath': '/dev/video0',
              'frameSource': 'capture', 'frameAgeS': 0.1}
    item = lambda: {x['id']: x for x in reg.snapshot(cameras=[camera], refresh=True)['devices']}['camera_FL']
    assert item()['status'] == 'warning' and item()['canConfirm']
    reg.confirm_camera('camera_FL', [camera])
    assert item()['status'] == 'verified' and reg.camera_role_confirmed('front_left') is True
    reg = DeviceRegistry(reg.path, topology=fake_topology, clock=lambda: 1001)
    assert reg.camera_role_confirmed('front_left') is True
    # Same unique USB serial after port renumbering: resolve current node anew.
    camera_device = fake_topology.devices[2]
    camera_device['topology'] = '1-9'
    camera_device['nodes'][0]['path'] = '/dev/video6'
    reg.usb(refresh=True)
    assert reg.camera_target('front_left', '/dev/video0') == '/dev/video6'
    camera['openedPath'] = '/dev/video6'
    assert item()['port'] == '/dev/video6'
    # Device replacement with another serial: never use the old numeric path.
    camera_device['serial'] = 'REPLACEMENT'
    reg.usb(refresh=True)
    assert reg.camera_target('front_left', '/dev/video0') == ''
    assert item()['port'] is None and item()['status'] == 'warning'
    # A cloned serial can match the socket but cannot prove a physical role.
    camera_device['serial'] = 'CAM-123'; camera_device['topology'] = '1-4'
    fake_topology.devices[3]['serial'] = 'CAM-123'
    reg.usb(refresh=True)
    assert reg.camera_target('front_left', '/dev/video0') == '/dev/video6'
    assert reg.camera_role_confirmed('front_left') is False
    assert item()['status'] == 'warning'
    # A different V4L2 interface is not silently accepted.
    camera_device['nodes'][0]['index'] = '7'
    reg.usb(refresh=True)
    assert reg.camera_target('front_left', '/dev/video0') == ''


def test_camera_missing_hint_and_clear_are_fail_closed(fake_topology, tmp_path):
    reg = DeviceRegistry(tmp_path / 'registry.json', topology=fake_topology)
    reg.set_hint('camera_RR', '/dev/video99')
    assert reg.camera_target('rear_right', '/dev/video3') == ''
    # Plugging an unobserved port in later is not enough: the operator must
    # associate it while present, because there was no identity to save.
    fake_topology.devices.append(usb('1-9', '1111:9999', 'fresh', [node('/dev/video99', 'video', index='0')]))
    reg.usb(refresh=True)
    assert reg.camera_target('rear_right', '/dev/video3') == ''
    reg.set_hint('camera_RR', '/dev/video99')
    assert reg.camera_target('rear_right', '/dev/video3') == '/dev/video99'
    reg.set_hint('camera_RR', '')
    assert reg.camera_target('rear_right', '/dev/video3') == ''
    assert DeviceRegistry(reg.path, topology=fake_topology).camera_target('rear_right', '/dev/video3') == ''


def test_kinect_is_verified_only_for_fresh_frame_from_selected_usb_port(fake_topology, tmp_path, monkeypatch):
    from robot_control import device_ports

    monkeypatch.setattr(device_ports, "role_port", lambda role: "usb:1-6" if role == "kinect" else "")
    reg = DeviceRegistry(tmp_path / "registry.json", topology=fake_topology, clock=lambda: 1000)
    kinect = {"connected": True, "lastStamp": 999.5, "ageS": .1,
              "spec": {"max_age_s": 1.5}, "captureSource": "freenect",
              "capturePort": "usb:1-6"}
    item = {d["id"]: d for d in reg.snapshot(kinect=kinect)["devices"]}["kinect"]
    assert item["status"] == "verified"
    assert item["port"] == "usb:1-6"
    assert item["captureSource"] == "freenect" and item["capturePort"] == "usb:1-6"

    kinect["capturePort"] = "usb:1-7"
    mismatch = {d["id"]: d for d in reg.snapshot(kinect=kinect)["devices"]}["kinect"]
    assert mismatch["status"] != "verified"

    kinect.update(capturePort="usb:1-6", lastStamp=1.0)
    stale = {d["id"]: d for d in reg.snapshot(kinect=kinect)["devices"]}["kinect"]
    assert stale["status"] != "verified"


def test_snapshot_observes_live_producers_not_cache_or_usb_presence(fake_topology, tmp_path):
    reg = DeviceRegistry(tmp_path / 'registry.json', topology=fake_topology, clock=lambda: 1000)
    reg.set_hint('wheel_FL', '/dev/ttyUSB1')  # intentionally wrong
    wheels = {'masterPort': {'auto': True, 'ready': False, 'error': 'другой USB занят',
                             'unclassified': ['/dev/ttyUSB9'], 'candidates': ['/dev/ttyUSB0', '/dev/ttyUSB9']},
              'motors': [{'id': 'FL', 'port': '/dev/ttyUSB0', 'online': True, 'firmware': 24, 'telemetryAgeS': .1},
                         {'id': 'FR', 'port': '/dev/ttyUSB1', 'online': True, 'firmware': 21, 'telemetryAgeS': .1}]}
    cameras = [{'id': 0, 'device': '/dev/video0', 'openedPath': '/dev/video0',
                'frameSource': 'external', 'frameAgeS': .2}]
    lidar = {'connected': True, 'source': 'api', 'scan_trusted': False, 'age_s': .1,
             'detected': {'port': '/dev/ttyUSB1'}}
    bms = {'connected': True, 'port': '/dev/ttyUSB1', 'ageS': 30}
    # Fresh arrival but ancient capture is not a current Kinect frame.
    kinect = {'connected': True, 'lastStamp': 1.0, 'ageS': .1, 'spec': {'max_age_s': 1.5}}
    snapshot = reg.snapshot(wheels=wheels, cameras=cameras, lidar=lidar, bms=bms, kinect=kinect)
    items = {d['id']: d for d in snapshot['devices']}
    assert items['wheel_FL']['port'] == '/dev/ttyUSB0' and items['wheel_FL']['status'] == 'verified'
    assert items['wheel_FR']['port'] is None
    assert items['camera_FL']['status'] == 'warning' and items['camera_FL']['port'] is None
    assert items['lidar']['status'] == 'missing' and items['lidar']['port'] is None
    assert items['bms']['status'] == 'missing' and items['bms']['port'] is None
    assert items['kinect']['status'] == 'warning' and 'устарел' in items['kinect']['label']
    assert items['kinect']['usbCandidate']['topology'] == '1-6'
    assert items['printer']['status'] == 'warning' and 'печать не проверена' in items['printer']['check']
    assert snapshot['wheelDiscovery']['unclassified'] == ['/dev/ttyUSB9']
    # Restart/cache is not an online signal. Only current producer snapshots count.
    again = DeviceRegistry(reg.path, topology=fake_topology, clock=lambda: 1001).snapshot()
    remembered = {d['id']: d for d in again['devices']}['wheel_FL']
    assert remembered['port'] is None and remembered['status'] != 'verified'
    assert remembered['remembered']['port'] == '/dev/ttyUSB0'


def test_live_lidar_bms_and_ros_reported_port_stay_distinct(fake_topology, tmp_path):
    reg = DeviceRegistry(tmp_path / 'registry.json', topology=fake_topology, clock=lambda: 1000)
    real_lidar = {'connected': True, 'source': 'serial:lds01', 'scan_trusted': True, 'age_s': .2,
                  'detected': {'port': '/dev/ttyUSB0'}}
    bms = {'connected': True, 'port': '/dev/ttyUSB1', 'ageS': .3, 'reason': 'ok'}
    items = {d['id']: d for d in reg.snapshot(lidar=real_lidar, bms=bms)['devices']}
    assert items['lidar']['port'] == '/dev/ttyUSB0' and items['lidar']['status'] == 'verified'
    assert items['bms']['port'] == '/dev/ttyUSB1' and items['bms']['status'] == 'verified'
    ros = {'connected': True, 'source': 'ros', 'scan_trusted': True, 'age_s': .2,
           'detected': {'port': '/dev/ttyUSB0'}, 'ros': {'supervisor': {
               'backend': 'zapret_lidar', 'port': '/dev/ttyUSB1'}}}
    item = {d['id']: d for d in reg.snapshot(lidar=ros)['devices']}['lidar']
    assert item['port'] is None and item['reportedPort'] == '/dev/ttyUSB1'
    assert 'не доказана' in item['detail']
    failed = {'connected': False, 'reason': 'Нет скана', 'ros': {'supervisor': {
        'state': 'failed', 'reason': 'нет пакета hls_lfcd_lds_driver', 'hint': 'проверьте установку'}}}
    item = {d['id']: d for d in reg.snapshot(lidar=failed)['devices']}['lidar']
    assert item['status'] != 'verified' and item['port'] is None
    assert all(text in item['detail'] for text in ('failed', 'нет пакета hls_lfcd_lds_driver', 'проверьте установку'))


@pytest.mark.parametrize('bad', [True, False, float('nan'), float('inf'), -1.0, 10 ** 400])
def test_untrusted_numeric_values_never_confirm_a_device(fake_topology, tmp_path, bad):
    path = tmp_path / 'registry.json'
    reg = DeviceRegistry(path, topology=fake_topology, clock=lambda: 1000)
    reg.set_hint('camera_FL', '/dev/video0')
    data = json.loads(path.read_text())
    data['hints']['camera_FL']['confirmedAt'] = bad
    data['verified']['wheel_FL'] = {'port': '/dev/ttyUSB0', 'verifiedAt': bad}
    path.write_text(json.dumps(data))
    reg = DeviceRegistry(path, topology=fake_topology, clock=lambda: 1000)
    camera = {'id': 0, 'device': '/dev/video0', 'openedPath': '/dev/video0',
              'frameSource': 'capture', 'frameAgeS': .1}
    assert not reg.camera_role_confirmed('front_left')
    wheels = {'masterPort': {'auto': True}, 'motors': [
        {'id': 'FL', 'online': True, 'firmware': 24, 'port': '/dev/ttyUSB0', 'telemetryAgeS': bad}]}
    kinect = {'connected': True, 'lastStamp': bad, 'ageS': bad, 'spec': {'max_age_s': bad}}
    items = {d['id']: d for d in reg.snapshot(wheels=wheels, cameras=[camera], kinect=kinect)['devices']}
    assert items['camera_FL']['status'] == 'warning'
    assert items['wheel_FL']['status'] != 'verified'
    assert items['kinect']['status'] == 'warning' and 'устарел' in items['kinect']['label']
    camera['frameAgeS'] = bad
    with pytest.raises(ValueError):
        reg.confirm_camera('camera_FL', [camera])


def test_corrupt_cache_and_simultaneous_hint_saves_are_safe(fake_topology, tmp_path):
    path = tmp_path / 'registry.json'
    path.write_text('{bad json', encoding='utf-8')
    reg = DeviceRegistry(path, topology=fake_topology)
    assert reg.error and not reg.records()[0]
    threads = [threading.Thread(target=reg.set_hint, args=(f'wheel_{wheel}', f'/dev/ttyUSB{i}'))
               for i, wheel in enumerate(('FL', 'FR', 'RL', 'RR'))]
    for thread in threads: thread.start()
    for thread in threads: thread.join()
    assert set(json.loads(path.read_text())['hints']) == {'wheel_FL', 'wheel_FR', 'wheel_RL', 'wheel_RR'}
    assert reg.error == ''


def test_registry_disk_stall_never_blocks_wheel_order_or_camera_readers(fake_topology, tmp_path, monkeypatch):
    import time
    reg = DeviceRegistry(tmp_path / 'registry.json', topology=fake_topology)
    reg.set_hint('camera_FL', '/dev/video0')
    entered, release = threading.Event(), threading.Event()
    original = reg._save_locked
    def stalled():
        entered.set()
        assert release.wait(3)
        return original()
    monkeypatch.setattr(reg, '_save_locked', stalled)
    thread = threading.Thread(target=reg.set_hint, args=('wheel_FL', '/dev/ttyUSB1'))
    thread.start()
    try:
        assert entered.wait(2)
        started = time.monotonic()
        assert reg.order_serial(['/dev/ttyUSB0', '/dev/ttyUSB1']) == ['/dev/ttyUSB0', '/dev/ttyUSB1']
        assert reg.camera_target('front_left', '/dev/video0') == '/dev/video0'
        assert time.monotonic() - started < .2
    finally:
        release.set()
        thread.join(timeout=4)
    assert not thread.is_alive()
    assert reg.order_serial(['/dev/ttyUSB0', '/dev/ttyUSB1'])[0] == '/dev/ttyUSB1'


def test_onboard_device_api_requires_marker_validates_and_does_not_touch_motor_routes(kiosk_client):
    assert kiosk_client.get('/devices').status_code == 200
    assert kiosk_client.get('/devices.js').status_code == 200
    snap = kiosk_client.get('/api/devices').json
    assert snap['ok'] and len(snap['devices']) == 12
    assert 'k-devices-open' in kiosk_client.get('/kiosk').text
    assert kiosk_client.post('/api/devices/hint', json={'role': 'wheel_FL', 'port': '/dev/ttyUSB88'}).status_code == 400
    header = {'X-Robot-Control': 'devices'}
    assert kiosk_client.post('/api/devices/hint', json={'role': 'wheel_FL', 'port': '/dev/ttyUSB88'}, headers=header).status_code == 200
    assert kiosk_client.post('/api/devices/hint', json={'role': 'wheel_FL', 'port': '/etc/passwd'}, headers=header).status_code == 400
    assert kiosk_client.post('/api/devices/hint', json={'role': 'wheel_FL', 'port': '', 'extra': 1}, headers=header).status_code == 400
    assert kiosk_client.post('/api/devices/hint', data='x' * 5000, headers=header).status_code == 413
    assert kiosk_client.post('/api/devices/camera/confirm', json={'role': 'camera_FL'}, headers=header).status_code == 400
    assert kiosk_client.get('/api/battery/scan').status_code == 405


def test_web_device_api_auth_csrf_and_fixed_onboard_proxy(client, operator, kiosk_client, monkeypatch):
    assert client.get('/devices').status_code in (302, 401)
    assert client.get('/api/devices').status_code in (302, 401)
    assert client.post('/api/devices/hint', json={}).status_code in (302, 401)
    assert login(client).status_code == 302
    assert 'nav-devices' in client.get('/').text
    assert 'console-devices-link' in client.get('/console').text
    assert client.get('/devices').status_code == 200
    calls = []
    def forward(req, timeout):
        calls.append((req.full_url, req.get_method(), dict(req.header_items())))
        parsed = urlsplit(req.full_url)
        response = kiosk_client.open(parsed.path + ('?' + parsed.query if parsed.query else ''),
                                     method=req.get_method(), data=req.data, headers=dict(req.header_items()))
        result = io.BytesIO(response.data)
        result.code = response.status_code
        result.headers = response.headers
        return result
    monkeypatch.setenv('RC_SLAM_PEER_URL', 'http://owner.example:8090/api/kiosk_state')
    monkeypatch.setattr(map_peer, 'urlopen', forward)
    assert client.get('/api/devices?refresh=1').json['ok']
    token = client.get('/api/control/session').json['csrfToken']
    payload = {'role': 'wheel_FL', 'port': '/dev/ttyUSB7'}
    assert client.post('/api/devices/hint', json=payload).status_code == 400
    assert client.post('/api/devices/hint', json=payload, headers={'X-Robot-Control': 'devices'}).status_code == 400
    good = {'X-Robot-Control': 'devices', 'X-CSRF-Token': token}
    assert client.post('/api/devices/hint', json=payload, headers=good).status_code == 200
    assert client.post('/api/devices/camera/confirm', json={'role': 'camera_FL'}, headers=good).status_code == 400
    # Starting an unclassified LDS after physical cable confirmation is an
    # onboard-only service action; no web proxy may forward it.
    assert client.post('/api/devices/lidar/prepare', json={'port': '/dev/ttyUSB7'}, headers=good).status_code == 404
    assert client.post('/api/devices/lidar/start', json={'token': 'x', 'confirmed': True}, headers=good).status_code == 404
    assert calls[0][0] == 'http://owner.example:8090/api/devices?refresh=1'
    assert calls[-2][0] == 'http://owner.example:8090/api/devices/hint'
    assert calls[-1][0] == 'http://owner.example:8090/api/devices/camera/confirm'
    assert all('Cookie' not in headers for _, _, headers in calls)
    # The remote UI reads serial candidates from this endpoint, not from the
    # inventory snapshot. It must forward GET, not POST, to the kiosk.
    from robot_control import device_ports
    monkeypatch.setattr(device_ports, '_serial_options', lambda topology=None: [
        {'port': '/dev/ttyUSB42', 'device': '/dev/ttyUSB42', 'exists': True}])
    response = client.get('/api/devices/ports')
    assert response.status_code == 200, response.get_data(as_text=True)
    assert response.json['options']['serial'][0]['port'] == '/dev/ttyUSB42'
    assert calls[-1][1] == 'GET' and calls[-1][0].endswith('/api/devices/ports')
    # Saving remains a POST through the same endpoint (the malformed body is
    # rejected by the real kiosk handler, not by the proxy).
    response = client.post('/api/devices/ports', json={'invalid': True}, headers=good)
    assert calls[-1][1] == 'POST' and calls[-1][0].endswith('/api/devices/ports')
    assert response.status_code in (200, 400, 422)


def test_web_peer_camera_paths_never_construct_a_second_owner(monkeypatch):
    from types import SimpleNamespace
    from robot_control import slam
    app = Flask(__name__)
    state = SimpleNamespace(source=SimpleNamespace(name='master-peer'),
                            snapshot=lambda: {'cameras': [{'id': 0}], 'motors': [], 'lidar': []})
    app.register_blueprint(slam.create_blueprint(state, csrf_header_ok=lambda: True))
    monkeypatch.setattr(slam.CameraManager, 'get_instance', lambda: pytest.fail('peer opened a camera'))
    monkeypatch.setattr(slam, 'peer_kiosk_url', lambda: 'http://owner:8090/api/kiosk_state')
    calls = []
    def forward(req, timeout):
        calls.append(req.full_url)
        frame = req.full_url.endswith('/frame')
        result = io.BytesIO(b'jpeg' if frame else b'{"ok":true,"cameras":[]}')
        result.code = 200
        result.headers = {'Content-Type': 'image/jpeg' if frame else 'application/json'}
        return result
    monkeypatch.setattr(map_peer, 'urlopen', forward)
    c = app.test_client()
    assert c.get('/api/cameras').json['ok']
    assert c.get('/api/camera/0/frame').data == b'jpeg'
    assert c.get('/api/camera/8/frame').status_code == 404
    assert c.get('/api/camera/settings').json['ok']
    from robot_control.vision.service import VisionService
    monkeypatch.setattr(VisionService, 'configure', lambda *a, **kw: pytest.fail('peer started local vision'))
    assert c.post('/api/vision/config', json={'enabled': True}).json['ok']
    assert calls == ['http://owner:8090/api/cameras', 'http://owner:8090/api/camera/0/frame',
                     'http://owner:8090/api/camera/settings', 'http://owner:8090/api/vision/config']


@pytest.mark.skipif(not os.environ.get('ZAPRET_BROWSER_NODE_MODULES'), reason='optional Chromium is not installed')
@pytest.mark.parametrize('remote', [False, True], ids=['onboard', 'authenticated-web'])
def test_camera_devices_page_end_to_end_with_synthetic_v4l2(kiosk_client, fake_topology, app, operator, monkeypatch, remote):
    """Browser workflow with a synthetic frame/USB tree, not a physical camera."""
    import subprocess
    from flask import jsonify, request
    from werkzeug.serving import WSGIRequestHandler, make_server
    from robot_control.camera import CameraManager

    kiosk = kiosk_client.application
    registry = kiosk.extensions['rc_devices']
    # Four physical cameras expose eight V4L2 nodes. Two image nodes are odd.
    devices = fake_topology.devices
    devices[3]['nodes'].append(node('/dev/video3', 'video', index='1'))
    for socket, image, meta in [('1-8', 5, 4), ('1-9', 7, 6)]:
        devices.append(usb(socket, '046d:0843', socket, [node(f'/dev/video{meta}', 'video', index='1'),
            node(f'/dev/video{image}', 'video', index='0')], product='C930e'))
    registry.topology = fake_topology
    registry.usb(refresh=True)
    frames = {}
    roles = ['front_left', 'rear_left', 'front_right', 'rear_right']
    paths = [f'/dev/video{n}' for n in (0, 2, 5, 7)]
    for key, path in zip(['FRONT', 'REAR', 'FRONT_RIGHT', 'REAR_RIGHT'], paths):
        monkeypatch.setenv('RC_CAMERA_' + key, path)

    class Cameras:
        cameras = {}
        def reconfigure(self, settings): pass
        def live(self, cid):
            return cid in frames and registry.camera_target(roles[cid], paths[cid]) == paths[cid]
        def list_cameras(self):
            return [{'id': i, 'device': p, 'openedPath': p if self.live(i) else None,
                     'frameAgeS': .1 if self.live(i) else None, 'frameSource': 'capture' if self.live(i) else ''}
                    for i, p in enumerate(paths)]
        def get_frame(self, cam_id): return frames.get(cam_id) if self.live(cam_id) else None
        def current_settings(self): return {}
    previous = CameraManager._instance
    CameraManager._instance = Cameras()

    @kiosk.post('/__test/frame/<int:cid>')
    def synthetic_frame(cid):
        frames[cid] = request.get_data()
        return jsonify(ok=True)

    @kiosk.post('/__test/swap-camera')
    def swap():
        fake_topology.devices[2]['serial'] = 'OTHER-CAMERA'
        registry.usb(refresh=True)
        return jsonify(ok=True)

    @kiosk.post('/__test/restore-camera')
    def restore():
        fake_topology.devices[2]['serial'] = 'CAM-123'
        registry.usb(refresh=True)
        return jsonify(ok=True)

    class Quiet(WSGIRequestHandler):
        def log_request(self, *args, **kwargs): pass
    server = make_server('127.0.0.1', 0, kiosk, threaded=True, request_handler=Quiet)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    web_server = web_thread = None
    try:
        board = f'http://127.0.0.1:{server.server_port}'
        origin = board
        if remote:
            monkeypatch.setenv('RC_SLAM_PEER_URL', board + '/api/kiosk_state')
            from robot_control.slam import make_source
            monkeypatch.setattr(app.extensions['rc_slam'], 'source', make_source('master', master_role='peer'))
            web_server = make_server('127.0.0.1', 0, app, threaded=True, request_handler=Quiet)
            web_thread = threading.Thread(target=web_server.serve_forever, daemon=True)
            web_thread.start()
            origin = f'http://127.0.0.1:{web_server.server_port}'
        result = subprocess.run(['node', str(Path(__file__).parent / 'js/devices_browser.mjs'),
                                 origin, board, 'remote' if remote else 'onboard'],
                                capture_output=True, text=True, timeout=90)
        assert result.returncode == 0, result.stdout + result.stderr
        assert 'camera confirmation, replacement and reset passed' in result.stdout
    finally:
        if web_server is not None:
            web_server.shutdown()
            web_server.server_close()
        if web_thread is not None:
            web_thread.join(timeout=3)
        server.shutdown()
        server.server_close()
        thread.join(timeout=3)
        CameraManager._instance = previous


def test_v4l_capability_reads_udev_properties_not_the_device(tmp_path):
    from robot_control.device_registry import video_capture_capability
    # Only stat the character device to derive the key; use a fixture for udev.
    dev = '/dev/null'
    rdev = os.stat(dev).st_rdev
    key = tmp_path / f'c{os.major(rdev)}:{os.minor(rdev)}'
    assert video_capture_capability(dev, tmp_path) is None
    for caps, expected in [(':capture:', True), (':metadata:', False), (':', False)]:
        key.write_text('E:ID_V4L_CAPABILITIES=' + caps + '\n')
        assert video_capture_capability(dev, tmp_path) is expected


def test_snapshot_includes_serial_fallback_and_kinect_missing_driver(tmp_path, monkeypatch):
    from robot_control import device_ports
    topology = MutableTopology([])
    reg = DeviceRegistry(tmp_path / 'registry.json', topology=topology)
    monkeypatch.setattr(device_ports, '_serial_options', lambda snapshot: [
        {'port': '/dev/ttyCH343USB0', 'device': '/dev/ttyCH343USB0', 'exists': True}])
    result = reg.snapshot(kinect={'drivers': {'backends': {'freenect': False}}})
    assert result['options']['serial'][0]['port'] == '/dev/ttyCH343USB0'
    kinect = next(item for item in result['devices'] if item['id'] == 'kinect')
    assert 'freenect' in kinect['detail']


def test_kinect_missing_pyusb_has_specific_diagnostic(tmp_path):
    reg = DeviceRegistry(tmp_path / 'registry.json', topology=MutableTopology([]))
    data = reg.snapshot(kinect={'drivers': {'backends': {'freenect': True}, 'pyusb': False}})
    kinect = next(item for item in data['devices'] if item['id'] == 'kinect')
    assert kinect['status'] == 'missing'
    assert 'PyUSB' in kinect['detail']
