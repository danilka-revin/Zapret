"""Ручное назначение портов: без автопоиска, с уникальностью и .env."""
from __future__ import annotations

import os
from pathlib import Path

import pytest

from robot_control import device_ports as ports

SERIAL_A = "/dev/ttyUSB0"
SERIAL_B = "/dev/ttyUSB1"
VIDEO_A = "/dev/video0"
VIDEO_B = "/dev/video2"


@pytest.fixture(autouse=True)
def clean_port_env(monkeypatch):
    keys = [ports.WHEEL_ENV_KEY, *[keys[0] for keys in ports.ROLE_ENV.values()]]
    for key in keys:
        monkeypatch.delenv(key, raising=False)
    yield
    # save_* пишут не только файл, но и os.environ (живое применение): убираем.
    for key in keys:
        os.environ.pop(key, None)


def test_wheel_ports_are_position_agnostic_and_deduplicated(monkeypatch):
    monkeypatch.setenv(ports.WHEEL_ENV_KEY, f"{SERIAL_A},{SERIAL_B},,{SERIAL_A}")
    assert ports.wheel_ports() == [SERIAL_A, SERIAL_B]


def test_validate_rejects_wrong_kind_and_duplicate_ports(monkeypatch):
    with pytest.raises(ports.PortError):
        ports.validate("camera_FL", SERIAL_A)      # для камеры нужен видеопорт
    with pytest.raises(ports.PortError):
        ports.validate("lidar", VIDEO_A)           # для лидара нужен UART
    monkeypatch.setenv("RC_CAMERA_FRONT", VIDEO_A)
    with pytest.raises(ports.PortError):
        ports.validate("camera_FR", VIDEO_A)       # один порт — одно устройство
    with pytest.raises(ports.PortError):
        ports.validate("wheels", SERIAL_A)


def test_wheels_cannot_repeat_and_cannot_steal_a_camera(monkeypatch):
    monkeypatch.setenv("RC_CAMERA_FRONT", VIDEO_A)
    with pytest.raises(ports.PortError):
        ports.validate_wheels([SERIAL_A, SERIAL_A])
    assert ports.validate_wheels([SERIAL_A, SERIAL_B]) == [SERIAL_A, SERIAL_B]


def test_save_wheels_writes_one_env_key_and_keeps_other_lines(tmp_path, monkeypatch):
    env = tmp_path / ".env"
    env.write_text("RC_SECRET_KEY=secret\nRC_LIDAR_PORT=/dev/ttyUSB9\n", encoding="utf-8")
    saved = ports.save_wheels([SERIAL_A, SERIAL_B], env_path=env)
    assert saved == [SERIAL_A, SERIAL_B]
    text = env.read_text(encoding="utf-8")
    assert "RC_WHEEL_PORTS=/dev/ttyUSB0,/dev/ttyUSB1" in text
    assert "RC_SECRET_KEY=secret" in text and "RC_LIDAR_PORT=/dev/ttyUSB9" in text
    assert os.environ[ports.WHEEL_ENV_KEY] == f"{SERIAL_A},{SERIAL_B}"


def test_payload_lists_wheels_and_nine_roles(monkeypatch):
    monkeypatch.setenv(ports.WHEEL_ENV_KEY, SERIAL_A)
    monkeypatch.setenv("RC_CAMERA_FRONT", VIDEO_A)
    payload = ports.payload()
    assert payload["ok"] and payload["manual"] is True
    assert payload["wheels"]["slots"] == [SERIAL_A, ""]
    assert payload["wheels"]["envKey"] == ports.WHEEL_ENV_KEY
    assert set(payload["roles"]) == set(ports.ROLE_ENV)
    assert len(payload["roles"]) == 9
    assert payload["roles"]["sensors"]["envKey"] == "RC_SENSOR_PORT"
    assert payload["roles"]["sensors"]["kind"] == "serial"
    assert payload["roles"]["camera_FL"]["port"] == VIDEO_A
    assert payload["roles"]["camera_FL"]["envKey"] == "RC_CAMERA_FRONT"
    assert {"serial", "video", "usb"} <= set(payload["options"])


def test_kiosk_ports_api_shows_manual_assignments_without_auth(kiosk_client):
    response = kiosk_client.get("/api/devices/ports")
    assert response.status_code == 200
    body = response.get_json()
    assert body["ok"] and body["manual"] is True and body["canEdit"] is True
    assert body["wheels"]["slots"] == ["", ""]
    assert len(body["roles"]) == 9
    assert body["roles"]["sensors"]["envKey"] == "RC_SENSOR_PORT"
    assert response.headers["Cache-Control"] == "no-store"


def test_kiosk_ports_save_requires_the_devices_header(kiosk_client):
    response = kiosk_client.post("/api/devices/ports", json={"role": "wheels", "ports": []})
    assert response.status_code == 400


def test_kiosk_ports_save_writes_wheel_ports(kiosk_client, monkeypatch):
    monkeypatch.setenv("RC_DEVICE_PORTS_FILE", str(Path(os.environ["RC_DEVICE_PORTS_FILE"])))
    response = kiosk_client.post(
        "/api/devices/ports",
        json={"role": "wheels", "ports": [SERIAL_A, SERIAL_B]},
        headers={"X-Robot-Control": "devices"},
    )
    assert response.status_code == 200, response.get_json()
    body = response.get_json()
    assert body["ok"] and "телеметрия" in body["message"]
    assert body["ports"]["wheels"]["slots"] == [SERIAL_A, SERIAL_B]
    env = Path(os.environ["RC_DEVICE_PORTS_FILE"])
    assert "RC_WHEEL_PORTS=/dev/ttyUSB0,/dev/ttyUSB1" in env.read_text(encoding="utf-8")


def test_kiosk_ports_save_rejects_duplicate_wheel_ports(kiosk_client):
    response = kiosk_client.post(
        "/api/devices/ports",
        json={"role": "wheels", "ports": [SERIAL_A, SERIAL_A]},
        headers={"X-Robot-Control": "devices"},
    )
    assert response.status_code == 400
    assert "дважды" in response.get_json()["error"]


def test_kiosk_camera_assignment_writes_env_and_reports_roles(kiosk_client, monkeypatch):
    from robot_control import camera_settings
    saved = {}

    def fake_apply(settings):
        saved.update(settings)
        if settings.get("front"):
            monkeypatch.setenv("RC_CAMERA_FRONT", settings["front"])
        return {"ok": True}

    monkeypatch.setattr(camera_settings, "apply_camera_settings", fake_apply)
    response = kiosk_client.post(
        "/api/devices/ports",
        json={"role": "camera_FL", "port": VIDEO_A},
        headers={"X-Robot-Control": "devices"},
    )
    assert response.status_code == 200, response.get_json()
    assert saved["front"] == VIDEO_A
    assert response.get_json()["ports"]["roles"]["camera_FL"]["port"] == VIDEO_A


def test_kiosk_sensor_port_save_applies_without_restart(kiosk_client, monkeypatch):
    from robot_control import sensor_module as sensor_client

    class FakeModule:
        def __init__(self):
            self.started = False
            self.stopped = False

        def start(self):
            self.started = True
            return self

        def stop(self):
            self.stopped = True

    previous = FakeModule()
    module = FakeModule()
    kiosk_client.application.extensions["rc_sensor_module"] = previous
    monkeypatch.setattr(sensor_client, "open_sensor_module", lambda **kwargs: module)
    response = kiosk_client.post(
        "/api/devices/ports",
        json={"role": "sensors", "port": SERIAL_A},
        headers={"X-Robot-Control": "devices"},
    )
    assert response.status_code == 200, response.get_json()
    assert "сразу" in response.get_json()["message"]
    assert module.started and previous.stopped
    assert kiosk_client.application.extensions["rc_sensor_module"] is module
    assert response.get_json()["ports"]["roles"]["sensors"]["port"] == SERIAL_A


def test_device_page_offers_manual_ports_and_no_camera_modal(kiosk_client):
    page = kiosk_client.get("/devices").get_data(as_text=True)
    assert 'id="ports-panel"' in page and 'id="wheel-slots"' in page
    assert 'id="sensor-port-summary"' in page
    assert "модуль датчиков" in page
    assert "Автопоиск портов отключён" in page
    screen = kiosk_client.get("/kiosk").get_data(as_text=True)
    assert "cam-settings-modal" not in screen
    assert "/devices" in screen  # ссылка на единственное место настройки


# ------------------- список портов: реальные USB-порты, без дублей ------------------- #
def node(path, kind, aliases=(), index=""):
    return {"path": path, "kind": kind, "aliases": list(aliases), "interface": "1.0",
            "index": index, "name": ""}


def usb(topology, vidpid, nodes=(), product="USB device", manufacturer="Maker", hub=False):
    return {"topology": topology, "vidPid": vidpid, "serial": "", "manufacturer": manufacturer,
            "product": product, "class": "09" if hub else "00", "interfaces": [],
            "busPath": "", "nodes": list(nodes), "connection": "через хаб · 1-2",
            "parent": "1-2", "isHub": hub}


class FakeRegistry:
    """Реестр устройств, у которого есть только снимок USB-топологии."""

    def __init__(self, devices):
        self.devices = devices
        self.calls = 0

    def usb(self, refresh=False):
        self.calls += 1
        return {"available": True, "devices": self.devices, "collectedAt": 1000}


def no_pyserial(monkeypatch):
    """Убрать pyserial из списка: проверяем именно топологию, а не /dev машины."""
    import serial.tools.list_ports as list_ports
    monkeypatch.setattr(list_ports, "comports", lambda: [])


def two_ports_topology():
    return FakeRegistry([
        usb("1-2.1", "1a86:7523", [node("/dev/ttyUSB0", "serial", [
            "/dev/serial/by-id/usb-1a86_A-if00-port0",
            "/dev/serial/by-path/pci-0:1.2-port0"])], product="CH340"),
        usb("1-2.2", "1a86:7523", [node("/dev/ttyUSB1", "serial", [
            "/dev/serial/by-id/usb-1a86_B-if00-port0"])], product="CH340"),
        usb("1-4", "046d:0843", [node("/dev/video0", "video",
                                     ["/dev/v4l/by-id/usb-Cam"], index="0")], product="Camera"),
        usb("1-6", "045e:02ae", product="Kinect"),
    ])


def test_serial_list_has_one_row_per_physical_port(monkeypatch):
    """by-id/by-path — псевдонимы одного порта, а не отдельные строки списка."""
    no_pyserial(monkeypatch)
    monkeypatch.setenv(ports.WHEEL_ENV_KEY, "/dev/ttyUSB0,/dev/serial/by-path/pci-0:1.2-port0")
    options = ports._serial_options(ports._topology(two_ports_topology()))
    assert [option["device"] for option in options] == ["/dev/ttyUSB0", "/dev/ttyUSB1"]
    first = options[0]
    assert first["port"] == "/dev/serial/by-id/usb-1a86_A-if00-port0"  # путь для .env
    assert first["usbPort"] == "1-2.1"                                 # реальный USB-порт
    assert first["byPath"] == "/dev/serial/by-path/pci-0:1.2-port0"
    assert first["name"] == "Maker · CH340"
    # Назначенный by-path не добавил вторую строку того же порта.
    assert len({option["port"] for option in options}) == 2


def test_offboard_uart_ports_are_not_offered(monkeypatch):
    """/dev/ttyS0…31 живут на плате и к USB не относятся — их в списке нет."""
    import types
    import serial.tools.list_ports as list_ports

    def port(device, hwid, description="n/a", manufacturer=None, product=None,
             location=""):
        return types.SimpleNamespace(device=device, hwid=hwid, description=description,
                                     manufacturer=manufacturer, product=product,
                                     location=location, interface=None)

    def fake_comports():
        return [
            port("/dev/ttyS0", ""),                       # встроенный UART платы
            port("/dev/ttyS4", "PNP0501"),
            port("/dev/ttyUSB5", "USB VID:PID=1A86:7523", description="USB Serial",
                 manufacturer="Maker", product="CH340", location="1-3:1.0"),
        ]

    monkeypatch.setattr(list_ports, "comports", fake_comports)
    options = ports._serial_options({"available": True, "devices": []})
    assert [option["device"] for option in options] == ["/dev/ttyUSB5"]
    assert options[0]["usbPort"] == "1-3"
    assert options[0]["vidPid"] == "1a86:7523"


def test_usb_only_list_keeps_kinect_camera_topology_but_not_other_nodes(monkeypatch):
    """У Kinect есть video-узел, но depth-драйверу нужна его USB-топология."""
    no_pyserial(monkeypatch)
    registry = FakeRegistry([
        usb("1-6", "045e:02ae", [node("/dev/video7", "video", index="0")],
            product="NUI Camera"),
        usb("1-7", "045e:02ad", product="NUI Audio"),
        usb("1-8", "1234:5678", [node("/dev/ttyUSB9", "serial")], product="Serial"),
    ])
    topology = ports._topology(registry)
    usb_options = ports._usb_options(topology)
    by_port = {option["port"]: option for option in usb_options}
    assert by_port["usb:1-6"]["kinect"] is True
    assert by_port["usb:1-7"]["kinect"] is False  # audio не глубина
    assert "usb:1-8" not in by_port             # обычный serial не дублируем
    video_options = ports._video_options(topology)
    assert video_options[0]["kinect"] is True   # не назначать как обзорную камеру


def test_camera_assignment_does_not_leak_into_the_serial_list(monkeypatch):
    """Видеопорт камеры раньше попадал в список последовательных портов."""
    no_pyserial(monkeypatch)
    monkeypatch.setenv("RC_CAMERA_FRONT", "/dev/video0")
    options = ports._serial_options(ports._topology(two_ports_topology()))
    assert all(option["device"].startswith("/dev/tty") for option in options)
    assert "/dev/video0" not in [option["port"] for option in options]


def test_ports_are_sorted_by_physical_usb_port(monkeypatch):
    no_pyserial(monkeypatch)
    registry = FakeRegistry([
        usb("1-10", "1a86:7523", [node("/dev/ttyUSB2", "serial")], product="CH340"),
        usb("1-9", "1a86:7523", [node("/dev/ttyUSB1", "serial")], product="CH340"),
        usb("2-1", "1a86:7523", [node("/dev/ttyUSB0", "serial")], product="CH340"),
    ])
    options = ports._serial_options(ports._topology(registry))
    assert [option["usbPort"] for option in options] == ["1-9", "1-10", "2-1"]


def test_disconnected_assignment_stays_visible_but_marked(monkeypatch):
    no_pyserial(monkeypatch)
    monkeypatch.setenv("RC_LIDAR_PORT", "/dev/ttyUSB7")
    options = ports._serial_options({"available": True, "devices": []})
    assert [option["port"] for option in options] == ["/dev/ttyUSB7"]
    assert options[0]["exists"] is False


def test_conflict_names_the_owner_and_how_to_free_it(monkeypatch):
    """«Порт занят» без имени владельца — бесполезно: оператор знает, что это BMS."""
    monkeypatch.setenv("RC_LIDAR_PORT", SERIAL_A)
    with pytest.raises(ports.PortError) as excinfo:
        ports.validate("bms", SERIAL_A)
    message = str(excinfo.value)
    assert "уже занят" in message
    assert "лидар" in message and "RC_LIDAR_PORT" in message
    assert "Сброс" in message            # что именно нажать, чтобы освободить

    monkeypatch.setenv(ports.WHEEL_ENV_KEY, SERIAL_B + ",,,")
    with pytest.raises(ports.PortError, match="колесо 1"):
        ports.validate("bms", SERIAL_B)


def test_sensor_module_port_is_reserved_too(monkeypatch):
    """Порт модуля датчиков задан в .env вручную — BMS/принтер не должны его занять."""
    monkeypatch.setenv("RC_SENSOR_PORT", SERIAL_B)
    with pytest.raises(ports.PortError, match="модуль датчиков"):
        ports.validate("bms", SERIAL_B)
    assert ports.assignment_owner(SERIAL_B) == "sensors"
    assert ports.owner_env("sensors") == "RC_SENSOR_PORT"


def test_sensor_module_port_can_be_validated_saved_and_cannot_be_stolen(monkeypatch, tmp_path):
    env = tmp_path / ".env"
    assert ports.validate("sensors", SERIAL_A) == SERIAL_A
    assert ports.save_role("sensors", SERIAL_A, env_path=env) == SERIAL_A
    assert "RC_SENSOR_PORT=/dev/ttyUSB0" in env.read_text(encoding="utf-8")
    assert ports.role_port("sensors") == SERIAL_A
    with pytest.raises(ports.PortError, match="модуль датчиков"):
        ports.validate("bms", SERIAL_A)
    assert ports.validate("sensors", "") == ""


def test_options_mark_ports_owned_by_another_device(monkeypatch):
    no_pyserial(monkeypatch)
    monkeypatch.setenv("RC_LIDAR_PORT", "/dev/ttyUSB0")
    rows = ports.options(registry=two_ports_topology())["serial"]
    by_device = {row["device"]: row for row in rows}
    assert by_device["/dev/ttyUSB0"]["owner"] == "lidar"
    assert by_device["/dev/ttyUSB0"]["ownerTitle"] == "лидар"
    assert by_device["/dev/ttyUSB0"]["ownerEnv"] == "RC_LIDAR_PORT"
    assert "owner" not in by_device["/dev/ttyUSB1"]


def test_payload_reads_the_topology_once(monkeypatch):
    """Три списка — один снимок sysfs: страница обновляется каждые 2,5 с."""
    no_pyserial(monkeypatch)
    registry = two_ports_topology()
    payload = ports.payload(registry=registry)
    assert registry.calls == 1
    assert len(payload["options"]["serial"]) == 2
    assert set(payload["options"]) == {"serial", "video", "usb"}  # ключи из devices.js


def test_video_fallback_without_sysfs_groups_links_but_never_guesses_by_parity(tmp_path, monkeypatch):
    from robot_control import camera_settings, device_registry
    # A pair of stable links, two unrelated bare nodes and an offline assignment.
    link = '/dev/v4l/by-path/pci-0000:00:14.0-usb-0:1:1.0-video-index'
    names = [link + '1', link + '0', '/dev/video2', '/dev/video3', '/dev/video88']
    real = {path: str(tmp_path / ('video' + str(i))) for i, path in enumerate(names)}
    for path in names[:-1]:
        Path(real[path]).touch()
    monkeypatch.setattr(camera_settings, 'candidate_video_paths', lambda: names)
    monkeypatch.setattr(ports, '_real', lambda path: real.get(path, path))
    monkeypatch.setattr(device_registry, 'video_capture_capability', lambda path: None)
    rows = ports._video_options({'devices': []})
    assert {r['device'] for r in rows} == {real[p] for p in names[1:]}
    assert next(r for r in rows if r['port'] == link + '0')['exists']
    assert not next(r for r in rows if r['device'] == real[names[-1]])['exists']


def test_reset_wheels_does_not_resurrect_startup_ports(monkeypatch, tmp_path):
    from robot_control import slam
    from types import SimpleNamespace
    captured = {}
    monkeypatch.setattr(slam, 'load_backend', lambda: SimpleNamespace(
        MasterSource=lambda **kwargs: captured.update(kwargs) or SimpleNamespace(**kwargs)))
    monkeypatch.setattr(slam.os.path, 'exists', lambda path: True)
    monkeypatch.delenv('RC_WHEEL_PORTS', raising=False)
    source = slam.make_source('master', wheel_ports=[SERIAL_A, SERIAL_B])
    assert source.port_provider() == [SERIAL_A, SERIAL_B]
    ports.save_wheels([], env_path=tmp_path / 'ports.env')
    assert os.environ['RC_WHEEL_PORTS'] == ''
    assert source.port_provider() == []
    ports.save_wheels([SERIAL_B], env_path=tmp_path / 'ports.env')
    assert source.port_provider() == [SERIAL_B]


@pytest.mark.parametrize('bad', [None, '/dev/ttyUSB0', [1], [SERIAL_A, SERIAL_B, '/dev/ttyUSB2'], {}])
def test_wheel_api_rejects_malformed_slots_without_changing_assignment(kiosk_client, bad):
    headers = {'X-Robot-Control': 'devices'}
    assert kiosk_client.post('/api/devices/ports', json={'role': 'wheels', 'ports': [SERIAL_A]}, headers=headers).status_code == 200
    response = kiosk_client.post('/api/devices/ports', json={'role': 'wheels', 'ports': bad}, headers=headers)
    assert response.status_code == 400
    assert kiosk_client.get('/api/devices/ports').json['wheels']['slots'] == [SERIAL_A, '']


def test_usb_uart_driver_names_are_selectable_without_autoprobing(monkeypatch):
    import types
    import serial.tools.list_ports as list_ports
    entries = [types.SimpleNamespace(device=path, hwid='USB VID:PID=1A86:55D4',
                                     manufacturer='QinHeng', product='UART',
                                     location='1-4:1.0', description='UART')
               for path in ('/dev/ttyCH343USB0', '/dev/ttyXRUSB1', '/dev/ttyCUSTOM2')]
    monkeypatch.setattr(list_ports, 'comports', lambda: entries)
    choices = ports._serial_options({'available': True, 'devices': []})
    for path in ('/dev/ttyCH343USB0', '/dev/ttyXRUSB1', '/dev/ttyCUSTOM2'):
        assert any(item['port'] == path for item in choices)
        assert ports.validate('lidar', path) == path
    with pytest.raises(ports.PortError):
        ports.validate('lidar', '/dev/../../etc/passwd')


def test_serial_alias_survives_when_driver_node_is_unknown(monkeypatch):
    no_pyserial(monkeypatch)
    link = '/dev/serial/by-id/usb-lidar'
    monkeypatch.setattr(ports.glob, 'glob', lambda pattern: [link] if pattern == '/dev/serial/by-id/*' else [])
    monkeypatch.setattr(ports.os.path, 'exists', lambda path: path == link)
    monkeypatch.setattr(ports, '_real', lambda path: '/dev/ttyCUSTOM0' if path == link else path)
    choices = ports._serial_options({'available': True, 'devices': []})
    assert [item['port'] for item in choices] == [link]
    assert ports.validate('lidar', link) == link


def test_lidar_assignment_is_saved_in_same_ports_file(kiosk_client):
    response = kiosk_client.post('/api/devices/ports', json={'role': 'lidar', 'port': SERIAL_A},
                                 headers={'X-Robot-Control': 'devices'})
    assert response.status_code == 200, response.get_json()
    target = Path(os.environ['RC_DEVICE_PORTS_FILE'])
    assert 'RC_LIDAR_PORT=' + SERIAL_A in target.read_text()
    assert response.json['ports']['roles']['lidar']['port'] == SERIAL_A
    assert kiosk_client.application.extensions['rc_lidar'] is None  # test mode: no hardware opened
