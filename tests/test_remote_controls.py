"""Authenticated remote motor control reaches the one onboard USB owner."""
import io
import json
import time
from urllib.error import URLError

import pytest

from conftest import login
from robot_control import map_peer, slam


class Reply(io.BytesIO):
    def __init__(self, body, code=200):
        super().__init__(json.dumps(body).encode())
        self.code = code


class Motors:
    supports_individual_drive = True
    name = 'master'
    supports_individual_steer = supports_drive = supports_calibration = True
    MAX_STEER_DEG = 100

    def __init__(self):
        self.calls = []

    def read(self):
        data = slam.load_backend().NoSource().read()
        data.update(linkOk=True, drive={'available': True, 'canDrive': True})
        return data

    def steer_module(self, module, angle):
        self.calls.append(('steer', module, angle))
        return {'ok': True}

    def zero_module(self, module):
        self.calls.append(('zero', module))
        return {'ok': True}

    def calibrate_module(self, module):
        self.calls.append(('calibrate', module))
        return {'ok': True}

    def set_pot_mode(self, action):
        self.calls.append(('pot_mode', action))
        return {'ok': True}

    def set_pot_hold(self, action):
        self.calls.append(('pot_hold', action))
        return {'ok': True, 'queued': True, 'potHold': action == 'on'}

    def drive(self, percent):
        self.calls.append(('drive', percent))
        return {'ok': True, 'percent': percent}

    def drive_module(self, module, percent):
        self.calls.append(('drive', module, percent))
        return {'ok': True, 'queued': True, 'module': module, 'percent': round(percent)}

    def drive_servo(self, value, module=None):
        self.calls.append(('servo', module, value))
        return {'ok': True, 'queued': True, 'value': value}

    def start_maneuver(self, name):
        self.calls.append(('maneuver', 'start', name))
        return {'ok': True, 'maneuver': {'name': name, 'state': 'steering'}}

    def stop_maneuver(self):
        self.calls.append(('maneuver', 'stop'))
        return {'ok': True, 'maneuver': {'state': 'cancelled'}}

    def set_maneuver_config(self, name, values):
        self.calls.append(('maneuver_config', name, values))
        return {'ok': True}


@pytest.fixture
def transport(kiosk_client, monkeypatch):
    motor = Motors()
    kiosk_client.application.extensions['rc_slam'].source = motor
    calls = []

    def forward(req, timeout):
        from urllib.parse import urlsplit
        calls.append((req.full_url, req.method, dict(req.header_items())))
        response = kiosk_client.open(urlsplit(req.full_url).path, method=req.method,
            data=req.data, headers=dict(req.header_items()), content_type='application/json')
        return Reply(response.json, response.status_code)

    monkeypatch.setattr(map_peer, 'urlopen', forward)
    return motor, calls


def headers(client, marker='steering'):
    return {'X-Robot-Control': marker,
            'X-CSRF-Token': client.get('/api/control/session').json['csrfToken']}


def test_controls_require_operator_and_csrf(client, operator, transport):
    assert client.get('/controls').status_code == 302
    assert client.get('/api/control/state').status_code in (302, 401)
    assert client.post('/api/control/drive', json={'percent': 8}).status_code in (302, 401)
    login(client)
    assert client.post('/api/control/drive', json={'percent': 8}).json['reason'] == 'request_header_required'
    assert client.post('/api/control/drive', json={'percent': 8},
                       headers={'X-Robot-Control': 'drive'}).json['reason'] == 'csrf_required'
    assert client.get('/api/control/steer').status_code == 405
    assert client.post('/api/control/arbitrary').status_code == 404
    assert transport[1] == []


def test_controls_page_reuses_full_motor_ui(client, operator):
    login(client)
    assert 'id="nav-controls"' in client.get('/').text
    assert 'id="console-controls-link"' in client.get('/console').text
    page = client.get('/controls')
    assert page.status_code == 200
    for name in ('swipe-motors-view', 'steer-slider-FL', 'steer-preset-grid',
                 'drive-forward', 'drive-back', 'drive-module-forward-FR',
                 'drive-module-back-FR', 'remote-drive-stop', 'wheel-port-settings', 'remote-estop'):
        assert f'id="{name}"' in page.text
    assert page.text.index('web_controls.js') < page.text.index('web_drive.js') < page.text.index('src="robot.js"')
    assert client.get('/web_controls.js').status_code == 200
    assert client.get('/web_drive.js').status_code == 200


@pytest.mark.parametrize('operation,body,marker,expected', [
    ('steer', {'module': 'FR', 'angle': 12}, 'steering', ('steer', 'FR', 12)),
    ('zero', {'module': 'FL'}, 'steering', ('zero', 'FL')),
    ('calibrate', {'module': 'ALL'}, 'steering', ('calibrate', 'ALL')),
    ('pot_mode', {'action': 'on'}, 'steering', ('pot_mode', 'on')),
    # Активное удержание угла идёт тем же маршрутом руления (fw24, ph 0|1).
    ('pot_hold', {'action': 'on'}, 'steering', ('pot_hold', 'on')),
    ('pot_hold', {'action': 'off'}, 'steering', ('pot_hold', 'off')),
    # Манёвры: старт/стоп пресета и правка его чисел идут как команды руления.
    ('maneuver', {'action': 'start', 'name': 'forward'}, 'steering',
     ('maneuver', 'start', 'forward')),
    ('maneuver', {'action': 'stop'}, 'steering', ('maneuver', 'stop')),
    ('maneuver_config', {'name': 'spin_left', 'values': {'angleDeg': 90, 'percent': 10}},
     'steering', ('maneuver_config', 'spin_left', {'angleDeg': 90, 'percent': 10})),
    ('drive', {'percent': -8}, 'drive', ('drive', -8)),
    ('drive', {'percent': 0}, 'drive', ('drive', 0)),
    # Тяга одного колеса идёт тем же маршрутом и тем же заголовком команды.
    ('drive', {'module': 'FL', 'percent': 6}, 'drive', ('drive', 'FL', 6)),
    ('drive', {'module': 'fr', 'percent': -3}, 'drive', ('drive', 'FR', -3)),
    ('drive', {'module': 'RL', 'percent': 0}, 'drive', ('drive', 'RL', 0)),
    ('drive', {'value': 150}, 'drive', ('servo', None, 150)),
    ('drive', {'module': 'fr', 'value': 40}, 'drive', ('servo', 'FR', 40)),
    ('drive', {'value': 0}, 'drive', ('servo', None, 0)),
])
def test_all_commands_reach_onboard_owner(client, operator, transport, operation, body, marker, expected):
    login(client)
    response = client.post('/api/control/' + operation, json=body, headers=headers(client, marker))
    assert response.status_code == 200, response.json
    assert transport[0].calls[-1] == expected
    assert all(url.startswith('http://127.0.0.1:8090/api/') for url, _, _ in transport[1])
    assert not hasattr(client.application.extensions['rc_slam'].source, 'links')
    telemetry = client.get('/api/control/state').json['data']
    assert telemetry['steeringControl']['available'] is True


@pytest.mark.parametrize('payload', [
    {'action': 'begin'},
    {'action': 'begin', 'extra': True},
    {'action': 'heartbeat', 'session': 'old', 'sequence': 42},
])
def test_web_never_forwards_legacy_freewheel_to_an_old_onboard_server(client, operator, transport, payload):
    login(client)
    response = client.post('/api/control/neutral', json=payload, headers=headers(client, 'drive'))
    assert response.status_code == 410 and response.json['reason'] == 'neutral_disabled'
    assert transport[1] == []  # even if the upstream still supports neutral


def test_web_forwards_only_brake_recovery(client, operator, transport):
    login(client)
    marker = headers(client, 'drive')
    for payload in ({'action': 'restore', 'extra': True}, {'action': []}, {}, []):
        response = client.post('/api/control/neutral', json=payload, headers=marker)
        assert response.status_code == 400
    assert transport[1] == []
    response = client.post('/api/control/neutral', json={'action': 'restore'}, headers=marker)
    assert response.status_code == 200 and response.json['phase'] == 'idle'
    assert len(transport[1]) == 1 and transport[1][0][0].endswith('/api/kiosk_neutral')


def test_onboard_rejections_remain_effective(client, operator, transport):
    login(client)
    # Предел тяги задан прошивкой: 100 % — можно, 101 % сервер отклоняет.
    assert client.post('/api/control/drive', json={'percent': 101},
                       headers=headers(client, 'drive')).status_code == 400
    assert client.post('/api/control/steer', json={'module': 'FL', 'angle': 101},
                       headers=headers(client)).status_code == 400
    stop = client.post('/api/control/estop', json={}, headers=headers(client, 'drive'))
    assert stop.status_code == 200 and stop.json['ok']
    response = client.post('/api/control/drive', json={'percent': 8}, headers=headers(client, 'drive'))
    assert response.status_code == 409 and response.json['reason'] == 'estop'
    assert client.post('/api/control/drive', json={'percent': 0},
                       headers=headers(client, 'drive')).status_code == 200


def test_pot_hold_needs_csrf_and_the_steering_header(client, operator, transport):
    """Удержание двигает колесо: без CSRF и заголовка команды его не отправить."""
    login(client)
    body = {'action': 'on'}
    assert client.post('/api/control/pot_hold', json=body,
                       headers={'X-Robot-Control': 'steering'}).json['reason'] == 'csrf_required'
    assert client.post('/api/control/pot_hold', json=body,
                       headers={'X-CSRF-Token': client.get('/api/control/session').json['csrfToken']}
                       ).json['reason'] == 'request_header_required'
    assert client.get('/api/control/pot_hold').status_code == 405
    assert transport[1] == []          # ни один отказ не дошёл до борта
    response = client.post('/api/control/pot_hold', json=body, headers=headers(client))
    assert response.status_code == 200 and response.json['ok']
    assert transport[0].calls[-1] == ('pot_hold', 'on')
    assert transport[1][-1][0] == 'http://127.0.0.1:8090/api/kiosk_pot_hold'


def test_offline_owner_fails_closed(client, operator, monkeypatch):
    login(client)
    def failed(*args, **kwargs):
        raise URLError('offline')
    monkeypatch.setattr(map_peer, 'urlopen', failed)
    assert client.get('/api/control/state').status_code == 503
    response = client.post('/api/control/drive', json={'percent': 8}, headers=headers(client, 'drive'))
    assert response.status_code == 503 and not response.json['ok']


def test_expired_remote_heartbeat_cannot_start_drive(kiosk_client, transport):
    hdr = {'X-Robot-Control': 'drive', 'X-Robot-Command-Deadline': str(time.time() - 1)}
    response = kiosk_client.post('/api/kiosk_drive', json={'percent': 8}, headers=hdr)
    assert response.status_code == 408 and response.json['reason'] == 'command_expired'
    assert transport[0].calls == []
    assert kiosk_client.post('/api/kiosk_drive', json={'percent': 0}, headers=hdr).status_code == 200


def test_remote_legacy_direction_controls_are_isolated_and_safe():
    import shutil
    import subprocess
    from pathlib import Path
    node = shutil.which('node')
    if not node:
        pytest.skip('node needed for remote direction controls test')
    result = subprocess.run([node, str(Path(__file__).parent / 'js/web_drive.js')],
                            capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stdout + result.stderr


def test_browser_transport_and_unload_stop():
    import shutil
    import subprocess
    from pathlib import Path
    node = shutil.which('node')
    if not node:
        pytest.skip('node needed for browser transport test')
    result = subprocess.run([node, str(Path(__file__).parent / 'js/web_controls.js')],
                            capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stdout + result.stderr


def test_manual_ports_cannot_be_saved_from_web_during_autodiscovery(client, operator, transport, monkeypatch, tmp_path):
    from robot_control import wheel_settings
    target = tmp_path / '.env'
    monkeypatch.setattr(wheel_settings, 'env_file_path', lambda: target)
    login(client)
    settings = client.get('/api/control/wheels/settings').json
    assert settings['auto'] and not settings['canEdit']
    result = client.post('/api/control/wheels/settings', json={'FR': '/dev/ttyUSB3'},
                         headers=headers(client, 'wheel-settings'))
    assert result.status_code == 410 and not result.json['ok']
    assert not target.exists()


def test_proxy_generates_deadline_and_does_not_forward_browser_auth_headers(client, operator, transport):
    login(client)
    hdr = headers(client, 'drive')
    hdr.update({'Authorization': 'do-not-forward', 'X-Robot-Command-Deadline': '99999999999999'})
    assert client.post('/api/control/drive', json={'percent': 8}, headers=hdr).status_code == 200
    forwarded = {key.lower(): val for key, val in transport[1][-1][2].items()}
    assert 'authorization' not in forwarded and 'x-csrf-token' not in forwarded
    deadline = float(forwarded['x-robot-command-deadline'])
    assert time.time() - 0.5 <= deadline <= time.time() + 0.5


def test_battery_tab_auth_full_ui_and_navigation(client, operator, transport):
    for path in ('/battery', '/api/control/battery', '/api/control/battery/report.csv'):
        assert client.get(path).status_code in (302, 401)
    assert not transport[1]
    login(client)
    assert 'id="nav-battery"' in client.get('/').text
    assert 'id="console-battery-link"' in client.get('/console').text
    page = client.get('/battery')
    assert page.status_code == 200
    assert 'data-remote-view="battery"' in page.text
    assert 'id="bms-setup-open" hidden' in page.text
    assert 'id="remote-battery-link"' in client.get('/controls').text
    for name in ('bms-soc', 'bms-summary', 'bms-cells', 'bms-cell-tiles', 'bms-spread',
                 'bms-fets', 'bms-faults', 'bms-counters', 'bms-temps', 'bms-passport',
                 'bms-thresholds', 'bms-report'):
        assert f'id="{name}"' in page.text
    assert page.text.index('web_controls.js') < page.text.index('src="robot.js"')


def test_battery_reads_only_existing_owner(client, operator, transport, kiosk_client, monkeypatch):
    from robot_control.battery import parse_snapshot
    # A complete 32-bank sample, no serial transport created on either server.
    basic = bytearray(27)
    basic[0:2] = (10240).to_bytes(2, 'big')
    basic[2:4] = (-1250).to_bytes(2, 'big', signed=True)
    basic[4:6] = (2500).to_bytes(2, 'big')
    basic[6:8] = (5000).to_bytes(2, 'big')
    basic[18:23] = bytes([0x21, 50, 3, 32, 0])
    cells = b''.join((3200 + i).to_bytes(2, 'big') for i in range(32))
    manager = kiosk_client.application.extensions['rc_battery']
    manager.port = '/dev/onboard-bms'
    manager._sample = parse_snapshot(bytes(basic), cells)
    manager._error = ''
    manager._device_name = 'JBD remote test'
    manager._thresholds = {'covp': (3.65, 'В')}
    manager._threshold_queue = []
    login(client)
    monkeypatch.setenv('RC_SLAM_PEER_URL', 'http://onboard.example:8090/api/kiosk_state')
    response = client.get('/api/control/battery')
    assert response.status_code == 200
    snapshot = response.json['battery']
    assert snapshot['connected']
    assert snapshot['data']['cellCount'] == 32
    assert snapshot['data']['deviceName'] == 'JBD remote test'
    assert snapshot['data']['thresholds'][0]['value'] == 3.65
    assert snapshot['data']['cells'][-1]['mv'] == 3231
    assert transport[1][-1][0] == 'http://onboard.example:8090/api/battery'
    report = client.get('/api/control/battery/report.csv')
    assert report.status_code == 200
    assert report.content_type.startswith('text/csv')
    text = report.data.decode('utf-8-sig')
    assert '32;3231' in text and 'JBD remote test' in text
    assert manager._thread is None
    assert transport[0].calls == []
    assert client.post('/api/control/battery', json={}).status_code == 405
    for operation in ('setup', 'port', 'probe', 'scan'):
        assert client.post('/api/control/battery/' + operation, json={}).status_code == 404


def test_battery_report_without_data_or_owner(client, operator, transport, monkeypatch):
    login(client)
    assert client.get('/api/control/battery/report.csv').status_code == 503
    def offline(*args, **kwargs):
        raise URLError('owner offline')
    monkeypatch.setattr(map_peer, 'urlopen', offline)
    assert client.get('/api/control/battery').status_code == 503
    assert client.get('/api/control/battery/report.csv').status_code == 503
    monkeypatch.setattr(map_peer, 'urlopen', lambda *args, **kwargs: Reply({'ok': True, 'battery': {}}))
    assert client.get('/api/control/battery/report.csv').status_code == 503


def test_remote_battery_renderer_and_startup(tmp_path):
    import shutil
    import subprocess
    from pathlib import Path
    node = shutil.which('node')
    if not node:
        pytest.skip('node is not installed')
    root = Path(__file__).resolve().parents[1]
    result = subprocess.run([node, str(root / 'tests/js/battery_screen.js'), '--remote'],
                            cwd=root, capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stdout + result.stderr
    fixture = tmp_path / 'remote-battery.json'
    fixture.write_text(json.dumps({'ok': True, 'data': {}, 'remoteView': 'battery'}))
    result = subprocess.run([node, str(root / 'tests/js/steering_screen.js'), str(fixture)],
                            cwd=root, capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stdout + result.stderr
    rendered = json.loads(result.stdout)
    assert rendered['batteryVisible'] and not rendered['motorsVisible']
    assert not rendered['drives']
    assert not rendered['renderErrors']


def test_remote_logs_read_board_journal_with_bounded_limit(client, operator, transport):
    assert client.get('/api/control/logs').status_code in (302, 401)
    login(client)
    from robot_control import eventlog
    eventlog.record('warn', 'Нет связи с FR', source='мастер')
    response = client.get('/api/control/logs?limit=400')
    assert response.status_code == 200
    data = response.json['data']
    assert data['entries'][-1]['group'] == 'wheels'
    assert data['groups']['wheels']['warnings'] == 1
    assert transport[1][-1][0].endswith('/api/kiosk_logs?limit=400')
    client.get('/api/control/logs?limit=999999&url=https://unrelated.example')
    assert transport[1][-1][0].endswith('/api/kiosk_logs?limit=5000')
    assert client.post('/api/control/logs', json={}).status_code == 405
    assert transport[0].calls == []


def test_remote_wasd_requires_auth_and_csrf_and_reaches_single_owner(client, operator, kiosk_client, transport):
    from test_keyboard_control import Wheels, straight
    source = Wheels()
    kiosk_client.application.extensions['rc_slam'].source = source
    body = {'action': 'begin'}
    assert client.post('/api/control/keyboard', json=body).status_code in (302, 401)
    login(client)
    assert client.post('/api/control/keyboard', json=body).json['reason'] == 'request_header_required'
    hdr = headers(client, 'drive')
    hdr['X-Robot-Command-Deadline'] = str(time.time() + 0.5)
    result = client.post('/api/control/keyboard', json=body, headers=hdr)
    assert result.status_code == 200, result.json
    token = result.json['session']
    arm = {'action': 'arm', 'session': token, 'sequence': 1, 'direction': 1, 'angles': straight()}
    permit = client.post('/api/control/keyboard', json=arm, headers=hdr).json['permit']
    drive = {'action': 'drive', 'session': token, 'sequence': 2,
             'percent': 8, 'angles': straight(), 'permit': permit}
    assert client.post('/api/control/keyboard', json=drive, headers=hdr).json['ok']
    assert source.commanded == 8
    stop = {'action': 'stop', 'session': token, 'sequence': 3}
    hdr.pop('X-Robot-Command-Deadline')  # STOP must never expire
    assert client.post('/api/control/keyboard', json=stop, headers=hdr).json['ok']
    assert source.commanded == 0
    assert any('/api/kiosk_keyboard' in url for url, _, _ in transport[1])


def test_fast_wheel_state_uses_authenticated_proxy(client, operator, transport):
    assert client.get('/api/control/wheel_state').status_code in (302, 401)
    login(client)
    response = client.get('/api/control/wheel_state')
    assert response.status_code == 200 and response.json['ok']
    assert 'lidar' not in response.json['data']
    assert transport[1][-1][0].endswith('/api/kiosk_wheel_state')


def test_remote_printer_requires_auth_and_csrf_and_only_forwards_fixed_routes(client, operator, transport):
    assert client.get('/api/control/printer').status_code in (302, 401)
    assert client.post('/api/control/printer/test', json={'requestId': 'safe-12345678901234567'}).status_code in (302, 401)
    login(client)
    assert client.post('/api/control/printer/test', json={}).json['reason'] == 'request_header_required'
    assert client.post('/api/control/printer/test', json={}, headers={'X-Robot-Control': 'printer'}).json['reason'] == 'csrf_required'
    assert transport[1] == []
    response = client.get('/api/control/printer')
    assert response.status_code == 200 and response.json['ok']
    assert transport[1][-1][0].endswith('/api/printer')
    result = client.post('/api/control/printer/test', json={'requestId': 'safe-12345678901234567'},
                         headers=headers(client, 'printer'))
    assert result.status_code == 409 and 'настроен' in result.json['error']
    assert transport[1][-1][0].endswith('/api/printer/test')
    assert transport[1][-1][2].get('X-robot-control') == 'printer'
    before = len(transport[1])
    assert client.post('/api/control/printer/raw', json={'bytes': 'ESC'}, headers=headers(client, 'printer')).status_code == 404
    assert client.get('/api/control/printer/preview?level=short%0D%0Aexample').status_code == 400
    assert len(transport[1]) == before
    page = client.get('/battery')
    assert page.status_code == 200 and 'id="receipt-panel"' in page.text
    assert client.get('/receipt.js').status_code == 200 and client.get('/receipt.css').status_code == 200


def test_remote_control_reaches_onboard_over_real_local_http(client, operator, kiosk_client, monkeypatch):
    """Real TCP between pульт and kiosk; Motors is a safe hardware stand-in."""
    import threading
    from werkzeug.serving import make_server

    motor = Motors()
    kiosk_client.application.extensions['rc_slam'].source = motor
    server = make_server('127.0.0.1', 0, kiosk_client.application, threaded=True)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    monkeypatch.setenv('RC_SLAM_PEER_URL', f'http://127.0.0.1:{server.server_port}/api/kiosk_state')
    try:
        assert client.get('/controls').status_code == 302
        login(client)
        assert client.get('/controls').status_code == 200
        for role in ('FL', 'FR', 'RL', 'RR'):
            response = client.post('/api/control/steer', json={'module': role, 'angle': 5},
                                   headers=headers(client))
            assert response.status_code == 200, response.json
            assert motor.calls[-1] == ('steer', role, 5)
            response = client.post('/api/control/drive', json={'module': role, 'percent': 3},
                                   headers=headers(client, 'drive'))
            assert response.status_code == 200, response.json
            assert motor.calls[-1] == ('drive', role, 3)
        stop = client.post('/api/control/drive', json={'percent': 0}, headers=headers(client, 'drive'))
        assert stop.status_code == 200 and motor.calls[-1] == ('drive', 0)
    finally:
        server.shutdown()
        thread.join(timeout=5)
    response = client.post('/api/control/drive', json={'percent': 3}, headers=headers(client, 'drive'))
    assert response.status_code == 503
