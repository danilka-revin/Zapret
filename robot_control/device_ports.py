"""Ручное назначение портов всех устройств робота.

Автопоиск портов отключён: ни один порт не назначается программой. Оператор
на бортовом экране (страница «Устройства») сам указывает:

* два порта колёсных модулей (передний FL+FR, задний RL+RR) — платы сами
  сообщают роли FL/FR/RL/RR в защищённой телеметрии fw22+, поэтому порядок
  портов не важен;
* отдельный видеопорт каждой из четырёх камер (FL, FR, RL, RR);
* порт лидара, Kinect, чекового принтера и BMS.

Значения хранятся в ``.env`` (те же ключи, что читают драйверы) и сразу
применяются к работающим подсистемам там, где это возможно. Никаких
«подсказок» вместо настроек: сохранённый путь — это назначение оператора,
а не доказательство типа устройства. Безопасность движения от этого не
меняется: колесо считается найденным только после свежей телеметрии с CRC.
"""
from __future__ import annotations

import glob
import os
import re
import secrets
import tempfile
from pathlib import Path
from typing import Any, Iterable

from .camera_settings import ENV_KEYS_BY_ROLE as CAMERA_ENV_KEYS
from .camera_settings import ENV_PRIMARY_KEYS as CAMERA_ENV_PRIMARY
from .camera_settings import ROLE_TO_LAYOUT
from .config import PROJECT_ROOT
from .sensor_layout import CAMERA_ENV_KEYS as LAYOUT_CAMERA_ENV_KEYS

# Физически колёс 4, но теперь они сидят по два на одной плате:
# слот 0 = Передний модуль (отвечает за FL + FR), слот 1 = Задний модуль (RL + RR).
WHEELS = ("FL", "FR", "RL", "RR")
WHEEL_TITLES = {"FL": "Переднее левое", "FR": "Переднее правое",
                "RL": "Заднее левое", "RR": "Заднее правое"}
MODULE_SLOTS = ("FRONT", "REAR")
MODULE_SLOT_TITLES = {"FRONT": "Передний модуль (FL + FR)",
                      "REAR": "Задний модуль (RL + RR)"}
WHEELS_PER_MODULE = {"FRONT": ("FL", "FR"), "REAR": ("RL", "RR")}

#: Один ключ на ДВА порта модулей (передний + задний). Порядок не важен —
#: каждая плата сама сообщает, какая она (передняя/задняя) в телеметрии.
WHEEL_ENV_KEY = "RC_WHEEL_PORTS"
#: Порт модуля датчиков задаётся вручную на странице /devices.
SENSOR_ENV_KEY = "RC_SENSOR_PORT"
#: Режим энкодеров: по умолчанию ВЫКЛЮЧЕН (пока они не установлены).
#: Записывается в .env как 0/1, отправляется на платы при подключении.
ENCODERS_ENV_KEY = "RC_WHEEL_ENCODERS_ENABLED"
WHEEL_SLOTS = 2

#: Роль страницы → ключ настроек камер (camera_settings).
CAMERA_SETTING: dict[str, str] = {
    "camera_FL": "front", "camera_FR": "front_right",
    "camera_RL": "rear", "camera_RR": "rear_right",
}


def _camera_role_keys(role: str) -> tuple[str, ...]:
    """Ключи ``.env`` одной камеры: пишем первый, читаем и алиасы.

    Камеры настраивают два модуля: страница «Устройства» пишет ключи
    ``camera_settings`` (``RC_CAMERA_FRONT``, ``RC_CAMERA_REAR``,
    ``RC_CAMERA_FRONT_RIGHT``, ``RC_CAMERA_REAR_RIGHT``), а открывает их
    ``sensor_layout`` — по ``RC_CAMERA_FL_PORT``/``RC_CAMERA_RL_PORT`` и
    алиасам. Раньше на роль приходился ровно один ключ, поэтому ``.env``,
    собранный по документации (``RC_CAMERA_FL_PORT=/dev/video0``), страница
    считала пустым: камера работала, а подтвердить её было нельзя.
    """
    setting = CAMERA_SETTING[role]
    names = [CAMERA_ENV_PRIMARY[setting], *CAMERA_ENV_KEYS[setting],
             *LAYOUT_CAMERA_ENV_KEYS[ROLE_TO_LAYOUT[setting]]]
    keys: list[str] = []
    for name in names:
        if name not in keys:
            keys.append(name)
    return tuple(keys)


#: Роль страницы → ключи .env (первый ключ — тот, что пишется).
ROLE_ENV: dict[str, tuple[str, ...]] = {
    "camera_FL": _camera_role_keys("camera_FL"),
    "camera_FR": _camera_role_keys("camera_FR"),
    "camera_RL": _camera_role_keys("camera_RL"),
    "camera_RR": _camera_role_keys("camera_RR"),
    "lidar": ("RC_LIDAR_PORT",),
    "kinect": ("RC_KINECT_PORT",),
    "bms": ("RC_BMS_PORT",),
    "printer": ("RC_PRINTER_PORT",),
    "sensors": (SENSOR_ENV_KEY,),
}
ROLE_TITLES: dict[str, str] = {
    "camera_FL": "Камера · передняя левая",
    "camera_FR": "Камера · передняя правая",
    "camera_RL": "Камера · задняя левая",
    "camera_RR": "Камера · задняя правая",
    "lidar": "Лидар",
    "kinect": "Kinect · глубина",
    "bms": "BMS · аккумулятор",
    "printer": "Чековый принтер",
    "sensors": "Модуль датчиков",
}
ROLE_KIND: dict[str, str] = {
    "camera_FL": "video", "camera_FR": "video",
    "camera_RL": "video", "camera_RR": "video",
    "lidar": "serial", "bms": "serial", "printer": "serial", "sensors": "serial", "kinect": "usb",
}
ROLE_ENV_HINTS: dict[str, str] = {
    "lidar": "Порт UART лидара. Сохраняется в .env и применяется сразу.",
    "kinect": "Выберите NUI Camera. После сохранения и перезапуска publisher привяжет libfreenect к этой USB-топологии через PyUSB; оставьте один Kinect и проверьте capturePort/свежие кадры.",
    "bms": "Порт USB-UART BMS (JBD). Сохраняется в .env и применяется сразу.",
    "printer": "Порт USB-UART принтера. Подтверждается физически и сразу включается.",
    "sensors": "Порт USB-UART модуля датчиков. Сохраняется в RC_SENSOR_PORT и применяется сразу.",
}

#: Кому принадлежит порт — так и пишем в ошибке, а не «занят».
OWNER_TITLES: dict[str, str] = {
    "wheel_1": "колесо 1", "wheel_2": "колесо 2",
    "camera_FL": "камера FL", "camera_FR": "камера FR", "camera_RL": "камера RL",
    "camera_RR": "камера RR",
    "lidar": "лидар", "kinect": "Kinect", "bms": "BMS", "printer": "принтер",
    # Не роль страницы: порт модуля датчиков задаётся вручную в .env, но занят он
    # так же, как остальные, — иначе BMS/принтер могли занять его молча.
    "sensors": "модуль датчиков",
}

SERIAL_RE = re.compile(r"^/dev/(?:tty[A-Za-z][A-Za-z0-9_-]*\d+|serial/by-(?:id|path)/[A-Za-z0-9_.:+-]+)$")
VIDEO_RE = re.compile(r"^/dev/(?:video\d+|v4l/by-(?:id|path)/[A-Za-z0-9_.:+-]+)$")
USB_RE = re.compile(r"^(?:usb:\d+-\d+(?:\.\d+)*|/dev/bus/usb/\d{3}/\d{3})$")
KIND_PATTERNS = {"serial": SERIAL_RE, "video": VIDEO_RE, "usb": USB_RE}


class PortError(ValueError):
    """Назначение порта отклонено; текст показывается оператору."""


def env_file_path() -> Path:
    """Файл настроек: ``.env`` проекта или явный путь (тесты/несколько бортов)."""
    override = (os.environ.get("RC_DEVICE_PORTS_FILE") or "").strip()
    if override:
        return Path(override)
    return PROJECT_ROOT / ".env"


def _real(path: str) -> str:
    try:
        return os.path.realpath(path)
    except OSError:
        return path


def _clean(value: Any) -> str:
    return re.sub(r"[\x00-\x1f\x7f]", "", str(value or "")).strip()


def env_value(*keys: str) -> str:
    """Первое непустое значение из окружения (``.env`` грузится при старте)."""
    for key in keys:
        value = _clean(os.environ.get(key))
        if value:
            return value
    return ""


def wheel_ports(raw: Iterable[str] | None = None) -> list[str]:
    """Два ручных порта колёсных модулей; позиция в списке не задаёт роль колеса."""
    if raw is None:
        source: Iterable[str] = (os.environ.get(WHEEL_ENV_KEY) or "").split(",")
    else:
        source = raw
    slots: list[str] = []
    seen: set[str] = set()
    for chunk in source:
        value = _clean(chunk)
        if value:
            real = _real(value)
            if real in seen:
                continue
            seen.add(real)
        slots.append(value)
    return (slots + [""] * WHEEL_SLOTS)[:WHEEL_SLOTS]


def role_port(role: str) -> str:
    keys = ROLE_ENV.get(role)
    if not keys:
        return ""
    return env_value(*keys)


def assignments() -> dict[str, str]:
    return {role: role_port(role) for role in ROLE_ENV}


def assigned_ports(except_role: str | None = None) -> dict[str, str]:
    """Все назначенные порты (включая колёса) для проверки уникальности."""
    out: dict[str, str] = {}
    for index, port in enumerate(wheel_ports()):
        if port and except_role != "wheels":
            out["wheel_" + str(index + 1)] = port
    for role in ROLE_ENV:
        if role == except_role:
            continue
        port = role_port(role)
        if port:
            out[role] = port
    return out


def owner_title(role: str) -> str:
    """Название устройства для сообщений оператору."""
    return OWNER_TITLES.get(role, role or "?")


def owner_env(role: str) -> str:
    """Ключ .env, где живёт это назначение (чтобы было понятно, что править)."""
    if role.startswith("wheel_"):
        return WHEEL_ENV_KEY
    if role == "sensors":
        return SENSOR_ENV_KEY
    keys = ROLE_ENV.get(role) or ()
    return keys[0] if keys else ""


def owners() -> dict[str, str]:
    """realpath порта → роль, которой он назначен прямо сейчас."""
    out: dict[str, str] = {}
    for index, value in enumerate(wheel_ports()):
        if value:
            out[_real(value)] = "wheel_%d" % (index + 1)
    for role, value in assignments().items():
        if value:
            out.setdefault(_real(value), role)
    return out


def assignment_owner(port: str, except_role: str | None = None) -> str:
    """Кому уже назначен этот путь (по realpath), или пустая строка."""
    if not port:
        return ""
    real = _real(port)
    for role, value in assigned_ports(except_role=except_role).items():
        if value == port or _real(value) == real:
            return role
    return ""


def validate(role: str, port: str) -> str:
    """Проверить путь и уникальность назначения. Пустая строка = «не назначен»."""
    port = _clean(port)
    if role == "wheels":
        raise PortError("Два порта колёс проверяются вместе (validate_wheels)")
    if role not in ROLE_ENV:
        raise PortError("Неизвестное устройство: %s" % role)
    if not port:
        return ""
    if len(port) > 256 or ".." in port:
        raise PortError("Недопустимый путь порта")
    kind = "serial" if role == "wheels" else ROLE_KIND[role]
    if not KIND_PATTERNS[kind].fullmatch(port):
        if kind == "video":
            raise PortError("Для камеры нужен видеопорт /dev/video… или /dev/v4l/…")
        if kind == "usb":
            raise PortError("Для Kinect нужна USB-топология вида usb:1-2")
        raise PortError("Выберите USB-порт /dev/ttyUSB…, /dev/ttyACM… или /dev/serial/…")
    owner = assignment_owner(port, except_role="wheels" if role == "wheels" else role)
    if owner:
        raise PortError("Порт уже занят: он назначен — %s (%s). Освободите его там кнопкой "
                        "«Сброс» и назначьте заново." % (owner_title(owner), owner_env(owner)))
    return port


def validate_wheels(ports: Iterable[Any]) -> list[str]:
    values = [_clean(value) for value in (ports or [])]
    values = (values + [""] * WHEEL_SLOTS)[:WHEEL_SLOTS]
    if any(len(value) > 256 or ".." in value for value in values):
        raise PortError("Недопустимый путь порта")
    seen: set[str] = set()
    for index, value in enumerate(values):
        if not value:
            continue
        if not SERIAL_RE.fullmatch(value):
            raise PortError("Порт %d: выберите USB-порт /dev/ttyUSB…, /dev/ttyACM… или /dev/serial/…"
                            % (index + 1))
        real = _real(value)
        if real in seen:
            raise PortError("Один USB-порт нельзя указать дважды")
        seen.add(real)
        owner = assignment_owner(value, except_role="wheels")
        if owner:
            raise PortError("Порт %d уже занят: он назначен — %s (%s). Освободите его там "
                            "кнопкой «Сброс» и назначьте заново."
                            % (index + 1, owner_title(owner), owner_env(owner)))
    return values


# --------------------------------------------------------------- .env запись #
def write_env(values: dict[str, str], env_path: Path | None = None) -> Path:
    """Атомарно записать ключи в ``.env``, не трогая остальные строки."""
    target = Path(env_path) if env_path is not None else env_file_path()
    lines = target.read_text(encoding="utf-8").splitlines() if target.is_file() else []
    out: list[str] = []
    written: set[str] = set()
    for raw in lines:
        stripped = raw.strip()
        key = stripped.split("=", 1)[0].strip() if "=" in stripped else ""
        if key in values:
            if key in written:
                continue
            written.add(key)
            out.append("%s=%s" % (key, values[key]))
        else:
            out.append(raw)
    for key, value in values.items():
        if key not in written:
            out.append("%s=%s" % (key, value))
    if not target.is_file() and not any(line.strip().startswith("RC_SECRET_KEY=") for line in out):
        out.insert(0, "RC_SECRET_KEY=%s" % secrets.token_urlsafe(48))
    target.parent.mkdir(parents=True, exist_ok=True)
    mode = 0o600
    try:
        mode = target.stat().st_mode & 0o777 or 0o600
    except OSError:
        pass
    fd, tmp_name = tempfile.mkstemp(prefix=".env-ports-", suffix=".tmp", dir=target.parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write("\n".join(out).rstrip() + "\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.chmod(tmp_name, mode)
        os.replace(tmp_name, target)
    finally:
        try:
            os.unlink(tmp_name)
        except FileNotFoundError:
            pass
    for key, value in values.items():
        # Empty is an explicit reset, not an absent setting: consumers must
        # not fall back to a stale startup assignment after a reset.
        os.environ[key] = value
    return target


def save_wheels(ports: Iterable[Any], env_path: Path | None = None) -> list[str]:
    values = validate_wheels(ports)
    write_env({WHEEL_ENV_KEY: ",".join(value for value in values if value)}, env_path=env_path)
    return values


def save_role(role: str, port: str, env_path: Path | None = None) -> str:
    value = validate(role, port)
    keys = ROLE_ENV[role]
    write_env({keys[0]: value}, env_path=env_path)
    return value


# ------------------------------------------------------------- список портов #
#
# Один физический USB-порт — одна строка списка. В /dev одно и то же устройство
# видно трижды: /dev/ttyUSB0, /dev/serial/by-id/… и /dev/serial/by-path/…, а
# ещё раз — как USB-устройство в топологии. Оператору нужен реальный порт,
# поэтому:
#
# * источник списка — USB-топология (sysfs): узел tty/video и его физический
#   порт (``usbPort`` = ``1-2.1``);
# * ``port`` — стабильный путь для .env (by-id для UART, by-path для камер),
#   ``device`` — фактический узел в /dev;
# * by-id/by-path никогда не попадают в список отдельными строками: это
#   псевдонимы одного и того же порта;
# * устройства, у которых есть tty/video-узел, не дублируются в списке
#   «только USB» — там остаются те, что адресуются исключительно топологией
#   (Kinect).

SERIAL_NODE_RE = re.compile(r"^/dev/tty(?:USB|ACM|CH343USB|CH341USB|XRUSB)\d+$")


def _usb_port_key(value: str) -> tuple:
    """Порядок физических портов: 1-1, 1-2.1, 2-1 — по числам, а не по строкам."""
    text = re.sub(r"^usb", "", str(value or ""))
    if not text:
        return (1, 0, ())
    bus, _, chain = text.partition("-")
    try:
        number = int(bus)
    except ValueError:
        return (1, 0, ())
    try:
        rest = tuple(int(piece) for piece in chain.split(".") if piece)
    except ValueError:
        rest = ()
    return (0, number, rest)


def _device_name(device: dict) -> str:
    """Человеческое имя устройства: «CH340 · USB Serial», а не vid:pid."""
    parts = [str(device.get(key) or "").strip() for key in ("manufacturer", "product")]
    parts = [part for part in parts if part and part.lower() != "n/a"]
    if parts:
        return " · ".join(dict.fromkeys(parts))
    return str(device.get("vidPid") or "USB-устройство")


def _alias(node: dict, folder: str) -> str:
    """Стабильный псевдоним узла (by-id/by-path), если udev его создал."""
    for alias in node.get("aliases") or ():
        if str(alias).startswith(folder):
            return str(alias)
    return ""


def _topology(registry=None) -> dict:
    """Снимок USB-топологии: из реестра устройства, иначе прямо из sysfs."""
    try:
        snapshot = registry.usb() if registry is not None else None
        if isinstance(snapshot, dict) and snapshot:
            return snapshot
    except Exception:  # noqa: BLE001 — без sysfs список соберётся по /dev
        pass
    try:
        from .device_registry import UsbTopology
        return UsbTopology().collect()
    except Exception:  # noqa: BLE001
        return {}


def _topology_nodes(topology: dict, kind: str):
    """Живые узлы нужного типа: (устройство, узел). Хабы пропускаются."""
    for device in (topology or {}).get("devices") or []:
        if device.get("isHub"):
            continue
        for node in device.get("nodes") or []:
            if node.get("kind") == kind:
                yield device, node


def _assigned_serial_ports() -> list[str]:
    """Назначенные последовательные порты (только они, без видеопортов)."""
    values: list[str] = []
    for value in list(wheel_ports()) + list(assignments().values()):
        if value and SERIAL_RE.fullmatch(value):
            values.append(value)
    return values


def _serial_options(topology: dict | None = None) -> list[dict[str, Any]]:
    """Последовательные порты: одна строка на физический USB-порт."""
    if topology is None:
        topology = _topology()
    options: list[dict[str, Any]] = []
    seen: set[str] = set()

    def add(option: dict[str, Any]) -> None:
        """Один порт — одна строка: сравниваем и путь узла, и его псевдонимы."""
        names = [option.get(key) for key in ("port", "device", "byId", "byPath")]
        names = [str(name) for name in names if name]
        if not names:
            return
        keys = set(names) | {_real(name) for name in names}
        if keys & seen:
            return
        seen.update(keys)
        options.append(option)

    for device, node in _topology_nodes(topology, "serial"):
        real = str(node.get("path") or "")
        by_id = _alias(node, "/dev/serial/by-id/")
        by_path = _alias(node, "/dev/serial/by-path/")
        add({"port": by_id or by_path or real, "device": real,
             "name": _device_name(device), "usbPort": str(device.get("topology") or ""),
             "vidPid": str(device.get("vidPid") or ""), "index": "",
             "byId": by_id, "byPath": by_path,
             "connection": str(device.get("connection") or ""),
             "exists": os.path.exists(real)})

    # Без sysfs (контейнер, старая сборка) — то, что сообщает pyserial. Путь
    # узла может отличаться от ttyUSB0 только в экзотике, и это тоже порт.
    try:
        from serial.tools import list_ports
        reported = list(list_ports.comports())
    except Exception:  # noqa: BLE001 — нет pyserial, останется glob
        reported = []
    for item in reported:
        real = str(getattr(item, "device", "") or "")
        if not real or real in seen:
            continue
        hwid = str(getattr(item, "hwid", "") or "")
        usb_port = str(getattr(item, "location", "") or "").split(":")[0]
        # /dev/ttyS0…31 живут на самой плате и к USB не относятся: их место в
        # списке — только если это настоящий USB-переходник.
        if not SERIAL_NODE_RE.fullmatch(real) and "USB" not in hwid.upper():
            continue
        name = " · ".join(part for part in (getattr(item, "manufacturer", None),
                                            getattr(item, "product", None))
                          if part and part != "n/a")
        vid_pid = ""
        match = re.search(r"VID:PID=([0-9A-Fa-f]{4}:[0-9A-Fa-f]{4})", hwid)
        if match:
            vid_pid = match.group(1).lower()
        add({"port": real, "device": real, "name": name or str(item.description or ""),
             "usbPort": usb_port, "vidPid": vid_pid,
             "index": "", "byId": "", "byPath": "", "connection": "",
             "exists": os.path.exists(real)})

    for real in sorted(path for prefix in ("ttyUSB", "ttyACM", "ttyCH343USB", "ttyCH341USB", "ttyXRUSB")
                       for path in glob.glob("/dev/" + prefix + "*") if SERIAL_NODE_RE.fullmatch(path)):
        add({"port": real, "device": real, "name": "последовательный порт",
             "usbPort": "", "vidPid": "", "index": "", "byId": "", "byPath": "",
             "connection": "", "exists": True})

    # Some USB-UART drivers use nonstandard tty names. Preserve existing udev
    # serial aliases even when pyserial/sysfs cannot classify the underlying node.
    for alias in sorted(glob.glob("/dev/serial/by-id/*") + glob.glob("/dev/serial/by-path/*")):
        if not SERIAL_RE.fullmatch(alias) or not os.path.exists(alias):
            continue
        real = _real(alias)
        add({"port": alias, "device": real, "name": "USB-UART (проверьте устройство)",
             "usbPort": "", "vidPid": "", "index": "",
             "byId": alias if "/by-id/" in alias else "",
             "byPath": alias if "/by-path/" in alias else "", "connection": "", "exists": True})

    # Назначенное, но отключённое: видно как «не подключено», а не пропадает.
    for value in _assigned_serial_ports():
        by_id = value if value.startswith("/dev/serial/by-id/") else ""
        by_path = value if value.startswith("/dev/serial/by-path/") else ""
        add({"port": value, "device": value, "name": "назначено в настройках",
             "usbPort": "", "vidPid": "", "index": "", "byId": by_id, "byPath": by_path,
             "connection": "", "exists": os.path.exists(value)})

    options.sort(key=lambda option: (_usb_port_key(option.get("usbPort")),
                                     str(option.get("device") or "")))
    return options


def _video_options(topology: dict | None = None, *, include_unlisted: bool = True) -> list[dict[str, Any]]:
    """One image input per physical USB camera, not one row per V4L2 node."""
    from .device_registry import KINECT_CAMERA_IDS, primary_video_node, video_capture_capability
    from .camera_settings import candidate_video_paths

    if topology is None:
        topology = _topology()
    devices = [d for d in topology.get("devices", []) if not d.get("isHub")]
    if include_unlisted:
        # Account for *all* siblings/aliases before the /dev fallback. Otherwise
        # the metadata node hidden below would come straight back as a new camera.
        known = {_real(path) for _, node in _topology_nodes(topology, "video")
                 for path in [node["path"], *node.get("aliases", [])]}
        unlisted: dict[str, dict] = {}
        for path in candidate_video_paths():
            real = _real(path)
            if real in known:
                continue
            # Without USB topology, udev links can still identify sibling indices.
            # Never pair unrelated raw /dev/videoN nodes based on their numbering.
            match = re.fullmatch(r"(/dev/v4l/by-(?:id|path)/.+)-video-index(\d+)", path) if os.path.exists(real) else None
            group = match[1] if match else real
            device = unlisted.setdefault(group, {"product": "V4L2", "nodes": []})
            device["nodes"].append({"path": real, "kind": "video", "aliases": [path] if path != real else [],
                                    "index": match[2] if match else "", "capture": video_capture_capability(real)})
        devices.extend(unlisted.values())

    options = []
    for device in devices:
        node = primary_video_node(device)
        if not node:
            continue
        real = node["path"]
        by_id = _alias(node, "/dev/v4l/by-id/")
        by_path = _alias(node, "/dev/v4l/by-path/")
        # The same model/serial on four cameras can collide in by-id. A socket
        # path is unambiguous at assignment; the registry separately tracks identity.
        options.append({"port": by_path or by_id or real, "device": real,
                        "name": _device_name(device), "usbPort": device.get("topology", ""),
                        "vidPid": device.get("vidPid", ""), "serial": device.get("serial", ""),
                        "index": node.get("index", ""), "byId": by_id, "byPath": by_path,
                        "kinect": device.get("vidPid") in KINECT_CAMERA_IDS,
                        "connection": device.get("connection", ""), "exists": os.path.exists(real)})
    options.sort(key=lambda option: (_usb_port_key(option["usbPort"]), option["device"]))
    return options


def _usb_options(topology: dict | None = None) -> list[dict[str, Any]]:
    """Устройства без tty/video-узла: их можно задать только топологией (Kinect)."""
    from .device_registry import KINECT_CAMERA_IDS
    if topology is None:
        topology = _topology()
    out = []
    for device in (topology or {}).get("devices") or []:
        # Kinect может одновременно иметь видеоноду (NUI Camera) и требовать
        # USB-топологию для depth-драйвера. Показываем её именно в списке USB;
        # остальные устройства с tty/video-нодой не дублируем.
        listed = [node for node in device.get("nodes") or ()
                  if node.get("kind") in ("serial", "video")]
        is_kinect = device.get("vidPid") in KINECT_CAMERA_IDS
        if device.get("isHub") or (listed and not is_kinect):
            continue
        out.append({"port": "usb:" + str(device.get("topology")),
                    "device": "usb:" + str(device.get("topology")),
                    "name": device.get("product") or "USB-устройство",
                    "usbPort": str(device.get("topology") or ""),
                    "vidPid": device.get("vidPid"), "index": "", "byId": "", "byPath": "",
                    "note": device.get("connection") or "",
                    "kinect": is_kinect,
                    "connection": device.get("connection") or "", "exists": True})
    out.sort(key=lambda option: _usb_port_key(option.get("usbPort")))
    return out


def _mark_owners(rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Пометить порты, уже занятые другим устройством: видно до нажатия «Сохранить»."""
    known = owners()
    for row in rows:
        real = _real(str(row.get("device") or row.get("port") or ""))
        role = known.get(real)
        if role:
            row["owner"] = role
            row["ownerTitle"] = owner_title(role)
            row["ownerEnv"] = owner_env(role)
    return rows


def options(registry=None) -> dict[str, list[dict[str, Any]]]:
    """Списки портов для выбора; топология читается один раз на все три списка."""
    topology = _topology(registry)
    return {"serial": _mark_owners(_serial_options(topology)),
            "video": _mark_owners(_video_options(topology)),
            "usb": _mark_owners(_usb_options(topology))}


def payload(registry=None, wheel_status: dict | None = None,
            env_path: Path | None = None) -> dict[str, Any]:
    """Текущие ручные назначения + списки доступных портов для выбора."""
    status = wheel_status if isinstance(wheel_status, dict) else {}
    modules = status.get("modules") if isinstance(status.get("modules"), dict) else {}
    roles = {}
    for role, title in ROLE_TITLES.items():
        port = role_port(role)
        roles[role] = {
            "title": title,
            "port": port,
            "envKey": ROLE_ENV[role][0],
            "kind": ROLE_KIND[role],
            "assigned": bool(port),
            "note": ROLE_ENV_HINTS.get(role, "Отдельный порт этой камеры."),
        }
    ports_options = options(registry)
    encoders_enabled = os.environ.get(ENCODERS_ENV_KEY, "0").strip() in ("1", "true", "yes", "on")
    return {
        "ok": True,
        "manual": True,
        "envFile": str(Path(env_path) if env_path is not None else env_file_path()),
        "wheels": {
            "envKey": WHEEL_ENV_KEY,
            "encodersEnvKey": ENCODERS_ENV_KEY,
            "encodersEnabled": encoders_enabled,
            "slots": wheel_ports(),
            "titles": [MODULE_SLOT_TITLES[m] for m in MODULE_SLOTS],
            "slotModules": {MODULE_SLOTS[i]: list(WHEELS_PER_MODULE[m])
                            for i, m in enumerate(MODULE_SLOTS)},
            "resolved": {wheel: modules.get(wheel) or "" for wheel in WHEELS},
            "ready": bool(status.get("ready")),
            "candidates": status.get("candidates") or [],
            "error": status.get("error"),
        },
        "roles": roles,
        "options": ports_options,
    }
