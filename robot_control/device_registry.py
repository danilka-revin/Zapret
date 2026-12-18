"""Robot device inventory and *untrusted* persistent discovery hints.

Only the onboard process owns the drivers. This module reads Linux sysfs and
existing driver snapshots; it never opens a USB device, probes a protocol, or
sends a command. A remembered port is not proof of a device's current role.
"""
from __future__ import annotations

import copy
import json
import math
import os
import re
import stat
import tempfile
import threading
import time
from pathlib import Path
from typing import Any

from .config import PROJECT_ROOT

WHEELS = ("FL", "FR", "RL", "RR")
CAMERA_ROLES = {"FL": "front_left", "FR": "front_right", "RL": "rear_left", "RR": "rear_right"}
CAMERA_IDS = {"FL": 0, "FR": 2, "RL": 1, "RR": 3}
ROLES = tuple([f"wheel_{x}" for x in WHEELS] + [f"camera_{x}" for x in WHEELS] +
              ["kinect", "lidar", "printer", "bms"])
ROLE_TITLES = {
    "wheel_FL": "Колесо · переднее левое", "wheel_FR": "Колесо · переднее правое",
    "wheel_RL": "Колесо · заднее левое", "wheel_RR": "Колесо · заднее правое",
    "camera_FL": "Камера · передняя левая", "camera_FR": "Камера · передняя правая",
    "camera_RL": "Камера · задняя левая", "camera_RR": "Камера · задняя правая",
    "kinect": "Kinect · глубина", "lidar": "Лидар", "printer": "Чековый принтер", "bms": "BMS · аккумулятор",
}
SERIAL_RE = re.compile(r"^/dev/(?:tty[A-Za-z][A-Za-z0-9_-]*\d+|serial/by-(?:id|path)/[A-Za-z0-9_.:+-]+)$")
VIDEO_RE = re.compile(r"^/dev/(?:video\d+|v4l/by-(?:id|path)/[A-Za-z0-9_.:+-]+)$")
USB_RE = re.compile(r"^(?:usb:\d+-\d+(?:\.\d+)*|/dev/bus/usb/\d{3}/\d{3}|/dev/usb/lp\d+)$")
TOPOLOGY_RE = re.compile(r"^\d+-\d+(?:\.\d+)*$")
# libfreenect's NUI/K4W camera IDs; v2 is recognized as a candidate only.
# USB descriptors alone do not bind a particular depth stream to the device.
KINECT_CAMERA_IDS = {"045e:02ae", "045e:02bf", "045e:02d9"}
MAX_ENTRIES = 256


def _finite_number(value: Any) -> bool:
    # bool is an int in Python, and converting an arbitrarily large JSON int
    # to a float can itself raise OverflowError.
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value)
    except (OverflowError, TypeError, ValueError):
        return False


def _text(path: Path, limit: int = 200) -> str:
    try:
        # sysfs attributes are short. Never allow control characters in the UI.
        with path.open("r", encoding="utf-8", errors="replace") as handle:
            return "".join(c for c in handle.read(limit + 1).strip()[:limit] if c.isprintable())
    except OSError:
        return ""


def _children(path: Path) -> list[Path]:
    try:
        return sorted(path.iterdir(), key=lambda item: item.name)[:MAX_ENTRIES]
    except OSError:
        return []


def _real(path: str) -> str:
    return os.path.realpath(path) if path else ""


def _meaningful_serial(value: str) -> bool:
    compact = re.sub(r"[^a-z0-9]", "", str(value or "").lower())
    return bool(compact and set(compact) != {"0"} and compact not in {"none", "unknown", "noserial"})


def _interface_name(path: Path) -> str:
    for parent in (path, *path.parents):
        if re.fullmatch(r"\d+-\d+(?:\.\d+)*:\d+\.\d+", parent.name):
            return parent.name.rsplit(":", 1)[-1]
    return ""


def video_capture_capability(path: str, udev_data: Path = Path("/run/udev/data")) -> bool | None:
    """udev's per-node V4L2 capabilities, without opening or probing the camera."""
    try:
        st = os.stat(path)
        if stat.S_ISCHR(st.st_mode):
            key = f"c{os.major(st.st_rdev)}:{os.minor(st.st_rdev)}"
            with (udev_data / key).open(errors="replace") as db:
                for line in db:
                    if line.startswith("E:ID_V4L_CAPABILITIES="):
                        return "capture" in line.strip().split("=", 1)[1].split(":")
    except OSError:
        pass
    return None  # no udev DB (e.g. a container) is not a negative capability


def primary_video_node(device: dict) -> dict | None:
    """One input per USB camera. Prefer actual capture, then UVC's index 0.

    The index is local to the camera, *not* the number/parity of /dev/videoN.
    A standalone capture node can have a nonzero index.
    """
    nodes = (n for n in device.get("nodes", []) if n.get("kind") == "video" and n.get("capture") is not False)
    return min(nodes, key=lambda n: (n.get("capture") is not True, str(n.get("index")) != "0", n["path"]),
               default=None)


def _video_input_error(device: dict, node: dict) -> str:
    if device.get("vidPid") in KINECT_CAMERA_IDS:
        return "Этот видеопорт относится к Kinect, а не к обзорной камере"
    # Real capture endpoints remain usable by exact path even on multi-stream
    # cameras. Only use the UVC index as a fallback within the same interface.
    capture = node.get("capture")
    if capture is True or (capture is None and str(node.get("index") or "") in ("", "0")):
        return ""
    primary = primary_video_node(device)
    if capture is None and not (primary and str(primary.get("index")) == "0" and
                                primary.get("interface") == node.get("interface")):
        return ""
    return (f"{node['path']} — служебный или дополнительный узел. " +
            (f"Выберите видеовход {primary['path']} (USB {device['topology']})." if primary else
             "У этой камеры не найден видеовход для захвата кадров."))


class UsbTopology:
    """Snapshot of physical USB devices and their tty/video/lp nodes via sysfs."""

    def __init__(self, sysroot: str | Path = "/sys", devroot: str | Path = "/dev"):
        self.sysroot = Path(sysroot)
        self.devroot = Path(devroot)

    def collect(self) -> dict[str, Any]:
        usb_dir = self.sysroot / "bus/usb/devices"
        available = usb_dir.is_dir()
        paths = _children(usb_dir)
        devices: dict[str, dict[str, Any]] = {}
        real_usb: dict[str, str] = {}
        for path in paths:
            vid, pid = _text(path / "idVendor").lower(), _text(path / "idProduct").lower()
            if not re.fullmatch(r"[0-9a-f]{4}", vid) or not re.fullmatch(r"[0-9a-f]{4}", pid):
                continue
            name = path.name
            bus, num = _text(path / "busnum"), _text(path / "devnum")
            bus_path = (str(self.devroot / "bus/usb" / bus.zfill(3) / num.zfill(3))
                        if bus.isdigit() and num.isdigit() and int(bus) <= 999 and int(num) <= 999 else "")
            devices[name] = {
                "topology": name, "vidPid": f"{vid}:{pid}", "serial": _text(path / "serial"),
                "manufacturer": _text(path / "manufacturer"), "product": _text(path / "product"),
                "class": _text(path / "bDeviceClass").lower(), "interfaces": [],
                "busPath": bus_path, "nodes": [],
            }
            real_usb[_real(str(path))] = name
        for path in paths:
            if ":" not in path.name:
                continue
            parent_name = path.name.split(":", 1)[0]
            if parent_name in devices:
                cls = _text(path / "bInterfaceClass").lower()
                if cls and cls not in devices[parent_name]["interfaces"]:
                    devices[parent_name]["interfaces"].append(cls)

        def parent_usb(path: Path) -> str:
            resolved = Path(_real(str(path)))
            for part in (resolved, *resolved.parents):
                if str(part) in real_usb:
                    return real_usb[str(part)]
            return ""

        classes = (("class/tty", "serial", re.compile(r"tty(?:USB|ACM|CH343USB|CH341USB|XRUSB)\d+")),
                   ("class/video4linux", "video", re.compile(r"video\d+")),
                   ("class/usb", "printer", re.compile(r"lp\d+")))
        for folder, kind, pattern in classes:
            for path in _children(self.sysroot / folder):
                if not pattern.fullmatch(path.name):
                    continue
                device_path = path / "device"
                usb_name = parent_usb(device_path)
                if not usb_name:
                    continue
                node_path = self.devroot / ("usb" if kind == "printer" else "") / path.name
                if not node_path.exists():
                    continue
                node = {"path": str(node_path), "kind": kind, "aliases": [],
                        "interface": _interface_name(Path(_real(str(device_path)))),
                        "index": _text(path / "index") if kind == "video" else "",
                        "name": _text(path / "name") if kind == "video" else ""}
                if kind == "video":
                    node["capture"] = video_capture_capability(str(node_path))
                devices[usb_name]["nodes"].append(node)

        nodes = [node for device in devices.values() for node in device["nodes"]]
        by_real = {_real(node["path"]): node for node in nodes}
        for folder in ("serial/by-id", "serial/by-path", "v4l/by-id", "v4l/by-path"):
            for path in _children(self.devroot / folder):
                if not path.exists():
                    continue
                node = by_real.get(_real(str(path)))
                if node is not None:
                    node["aliases"].append(str(path))
        for device in devices.values():
            name = device["topology"]
            if "." in name and TOPOLOGY_RE.fullmatch(name):
                parent = name.rsplit(".", 1)[0]
            elif TOPOLOGY_RE.fullmatch(name):
                parent = "usb" + name.split("-", 1)[0]
            else:
                parent = ""
            upstream = devices.get(parent)
            device["parent"] = parent
            device["connection"] = (
                ("через " + (upstream["product"] or "USB-хаб") + " · " + parent)
                if upstream and parent and not parent.startswith("usb") else
                ("порт компьютера · " + parent if parent else "USB-топология неизвестна"))
            device["isHub"] = device["class"] == "09" or "09" in device["interfaces"]
            device["printerClass"] = device["class"] == "07" or "07" in device["interfaces"]
        return {"available": available, "devices": list(devices.values()), "collectedAt": time.time()}


def _find_port(topology: dict, port: str) -> tuple[dict | None, dict | None]:
    """Find a live node or physical USB path; no stale path is treated as present."""
    for device in topology.get("devices", []):
        if port == "usb:" + device["topology"] or (device.get("busPath") and port == device["busPath"]):
            return device, None
        for node in device["nodes"]:
            if port == node["path"] or port in node["aliases"]:
                return device, node
            if port and os.path.exists(port) and _real(port) == _real(node["path"]):
                return device, node
    return None, None


def _identity(device: dict | None, node: dict | None) -> dict | None:
    if not device:
        return None
    return {"vidPid": device.get("vidPid", ""), "serial": device.get("serial", ""),
            "topology": device.get("topology", ""), "kind": (node or {}).get("kind", "usb"),
            "interface": (node or {}).get("interface", ""), "index": (node or {}).get("index", "")}


def _camera_identity(topology: dict, device: dict, node: dict, previous=None) -> dict:
    identity = _identity(device, node)
    # Four identical cameras may even share a serial. Unplugging three must not
    # promote the survivor to the "unique" camera of every disconnected role.
    serial = identity["serial"]
    if _meaningful_serial(serial) and (
        sum(d.get("vidPid") == identity["vidPid"] and d.get("serial") == serial
            for d in topology.get("devices", [])) > 1 or
        (isinstance(previous, dict) and previous.get("sharedSerial") and previous.get("serial") == serial)
    ):
        identity["sharedSerial"] = True
    return identity


def _resolve_identity(topology: dict, identity: Any) -> tuple[dict | None, dict | None, str]:
    """Re-match an old observation against current USB; duplicated serials are weak.

    A VID:PID or a socket never proves physical role. For cameras a port match
    is usable for a stream only after the operator associated the camera; the
    UI explicitly calls out that identical devices could have been swapped.
    """
    if not isinstance(identity, dict) or not re.fullmatch(r"[0-9a-f]{4}:[0-9a-f]{4}", str(identity.get("vidPid", ""))):
        return None, None, "unverified"
    candidates = [d for d in topology.get("devices", []) if d.get("vidPid") == identity["vidPid"]]
    serial = identity.get("serial") if isinstance(identity.get("serial"), str) else ""
    if _meaningful_serial(serial):
        matches = [d for d in candidates if d.get("serial") == serial]
        if len(matches) == 1 and not identity.get("sharedSerial"):
            device, confidence = matches[0], "serial"
        else:
            # Cloned/duplicated serials can distinguish a socket, not a device.
            by_socket = [d for d in matches if d.get("topology") == identity.get("topology")]
            if len(by_socket) != 1:
                return None, None, "ambiguous" if matches else "changed"
            device, confidence = by_socket[0], "socket"
    else:
        by_socket = [d for d in candidates if d.get("topology") == identity.get("topology")]
        if len(by_socket) != 1:
            return None, None, "changed"
        device, confidence = by_socket[0], "socket"
    kind = identity.get("kind")
    if kind == "usb":
        return device, None, confidence
    matches = [n for n in device.get("nodes", []) if n.get("kind") == kind and
               (kind != "video" or n.get("capture") is not False) and
               n.get("interface", "") == identity.get("interface", "") and
               n.get("index", "") == identity.get("index", "")]
    if len(matches) != 1:
        return None, None, "ambiguous" if matches else "changed"
    return device, matches[0], confidence


def _camera_assigned_port(role: str) -> str:
    """Порт камеры, который оператор назначил в настройках (``.env``)."""
    try:
        from .device_ports import role_port
        return str(role_port(role) or "")
    except Exception:  # noqa: BLE001 — страница устройств работает и без настроек
        return ""


def _valid_hint(role: str, value: Any) -> str:
    if role not in ROLES or not isinstance(value, str):
        raise ValueError("Неизвестное устройство или неверный тип порта")
    if any(ord(c) < 32 for c in value):
        raise ValueError("Недопустимые управляющие символы в пути")
    port = value.strip()
    if not port:
        return ""
    if len(port) > 256 or ".." in port:
        raise ValueError("Недопустимый путь порта")
    allowed = ((VIDEO_RE,) if role.startswith("camera_") else
               (SERIAL_RE,) if role.startswith("wheel_") or role in {"lidar", "bms"} else
               (USB_RE, SERIAL_RE) if role == "printer" else (USB_RE,))
    if not any(pattern.fullmatch(port) for pattern in allowed):
        raise ValueError("Укажите подходящий путь /dev/… или выберите обнаруженное USB-устройство")
    return port


class DeviceRegistry:
    def __init__(self, path: str | Path | None = None, *, topology: UsbTopology | None = None,
                 clock=time.time):
        self.path = Path(path or os.environ.get("RC_DEVICE_REGISTRY_FILE") or
                         PROJECT_ROOT / "data" / "device_registry.json")
        self.topology = topology or UsbTopology()
        self.clock = clock
        self._lock = threading.RLock()
        self._topology_lock = threading.Lock()
        self._topology_data: dict | None = None
        self._topology_time = 0.0
        self._data: dict[str, Any] = {"version": 1, "hints": {}, "verified": {}}
        # Read-only published snapshots: the wheel dispatcher and camera
        # readers must never wait for a registry fsync or a sysfs scan.
        self._fast_hints: dict[str, Any] = {}
        self._fast_priorities: dict[str, frozenset[str]] = {}
        self.error = ""
        self._load()
        self._fast_hints = copy.deepcopy(self._data["hints"])
        try:
            self._refresh_priorities(self.usb(refresh=True))
        except Exception:  # noqa: BLE001 — full discovery works without a cache
            self._fast_priorities = {}

    def _load(self) -> None:
        try:
            if not self.path.exists():
                return
            if self.path.stat().st_size > 256_000:
                raise ValueError("файл слишком большой")
            value = json.loads(self.path.read_text(encoding="utf-8"))
            if not isinstance(value, dict) or value.get("version") != 1:
                raise ValueError("неизвестный формат")
            for section in ("hints", "verified"):
                if not isinstance(value.get(section), dict):
                    raise ValueError("неверный раздел")
                self._data[section] = {role: item for role, item in value[section].items()
                                       if role in ROLES and isinstance(item, dict)}
        except (OSError, ValueError, TypeError, UnicodeError) as exc:
            self.error = "Не удалось прочитать сохранённые подсказки: " + str(exc)
            self._data = {"version": 1, "hints": {}, "verified": {}}

    def _save_locked(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        fd, tmp = tempfile.mkstemp(prefix=".devices-", suffix=".tmp", dir=self.path.parent)
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as handle:
                json.dump(self._data, handle, ensure_ascii=False, sort_keys=True, separators=(",", ":"))
                handle.write("\n")
                handle.flush()
                os.fsync(handle.fileno())
            os.chmod(tmp, 0o600)
            os.replace(tmp, self.path)
            self.error = ""
        finally:
            try:
                os.unlink(tmp)
            except FileNotFoundError:
                pass

    def usb(self, *, refresh: bool = False) -> dict:
        with self._topology_lock:
            if refresh or self._topology_data is None or time.monotonic() - self._topology_time > 0.75:
                self._topology_data = self.topology.collect()
                self._topology_time = time.monotonic()
            return self._topology_data

    def set_hint(self, role: str, value: Any) -> dict:
        port = _valid_hint(role, value)
        topology = self.usb(refresh=True)
        device, node = _find_port(topology, port) if port else (None, None)
        if role.startswith("camera_") and device and (not node or node.get("kind") != "video"):
            raise ValueError("Для камеры нужен видеопорт этого USB-устройства")
        if role.startswith("camera_") and port and not device and video_capture_capability(port) is False:
            raise ValueError(f"{port} не поддерживает захват кадров. Выберите видеовход камеры.")
        hint = ({"port": port, "identity": _identity(device, node), "updatedAt": self.clock()} if port else
                {"port": "", "identity": None, "disabled": True, "updatedAt": self.clock()}
                if role.startswith("camera_") else None)
        with self._lock:
            previous = copy.deepcopy(self._data)
            if role.startswith("camera_") and device:
                for other, old in self._data["hints"].items():
                    if other == role or not other.startswith("camera_"):
                        continue
                    other_device, _, _ = _resolve_identity(topology, old.get("identity"))
                    if other_device and other_device["topology"] == device["topology"]:
                        raise ValueError("Эта физическая камера уже указана для другой роли")
                error = _video_input_error(device, node)
                if error:
                    raise ValueError(error)
                prior = self._data["hints"].get(role, {}).get("identity")
                hint["identity"] = _camera_identity(topology, device, node, prior)
            if hint is None:
                self._data["hints"].pop(role, None)
            else:
                self._data["hints"][role] = hint
            try:
                self._save_locked()
            except OSError:
                self._data = previous
                raise
            self._fast_hints = copy.deepcopy(self._data["hints"])
        self._refresh_priorities(topology)
        return {"ok": True, "role": role, "hint": copy.deepcopy(hint)}

    def clear_hint(self, role: str) -> dict:
        """Убрать подсказку роли; назначение порта остаётся в настройках (.env)."""
        if role not in ROLES:
            raise ValueError("Неизвестное устройство")
        with self._lock:
            if role not in self._data["hints"]:
                return {"ok": True, "role": role, "hint": None}
            previous = copy.deepcopy(self._data)
            self._data["hints"].pop(role, None)
            try:
                self._save_locked()
            except OSError:
                self._data = previous
                raise
            self._fast_hints = copy.deepcopy(self._data["hints"])
        try:
            self._refresh_priorities(self.usb())
        except Exception:  # noqa: BLE001 — подсказка уже удалена
            pass
        return {"ok": True, "role": role, "hint": None}

    def confirm_camera(self, role: str, cameras: list) -> dict:
        """Record the operator's visual confirmation, never an inferred role.

        Оператор смотрит на изображение и говорит, что камера стоит именно
        здесь. Раньше это работало только при живой подсказке реестра: если
        камеру назначали до её появления в sysfs, подсказка терялась и
        подтверждение становилось невозможным навсегда. Теперь достаточно
        свежего кадра с того порта, который оператор назначил в настройках;
        USB-идентичность, если она видна, при подтверждении обновляется.
        """
        if role not in {"camera_" + key for key in WHEELS}:
            raise ValueError("Неизвестная камера")
        key = role.removeprefix("camera_")
        cam = next((c for c in cameras if isinstance(c, dict) and c.get("id") == CAMERA_IDS[key]), {})
        frame_age = cam.get("frameAgeS")
        opened = cam.get("openedPath")
        if (cam.get("frameSource") != "capture" or not isinstance(opened, str) or not opened or
                not _finite_number(frame_age) or not 0 <= frame_age < 2):
            raise ValueError("Нет свежего кадра с указанной камеры; дождитесь изображения на карточке")
        topology = self.usb(refresh=True)
        assigned = _camera_assigned_port(role)
        with self._lock:
            stored = self._data["hints"].get(role)
            hint = dict(stored) if isinstance(stored, dict) else {}
            if hint.get("disabled"):
                hint = {}  # «Сброс»: назначения больше нет
            known = str(hint.get("port") or assigned or "")
            if not known:
                raise ValueError("Сначала укажите порт камеры")
            device, node, confidence = _resolve_identity(topology, hint.get("identity"))
            if node is not None and node.get("kind") == "video":
                # Прежнее устройство живо, но стоит на другом узле: кадры идут
                # не с него. Подтверждать чужое изображение нельзя.
                if _real(node["path"]) != _real(opened):
                    raise ValueError("Кадры идут не с назначенного порта; сверьте порт и кабель")
            else:
                known_paths = {_real(path) for path in (hint.get("port"), assigned) if path}
                if _real(opened) not in known_paths:
                    raise ValueError("Кадры идут не с назначенного порта; сверьте порт и кабель")
                # Устройство заменили или оно ещё не было сверено: смотрим,
                # что сейчас стоит на этом порту, и фиксируем новую личность.
                device, node = _find_port(topology, opened)
                if node is not None and node.get("kind") != "video":
                    device, node = None, None
            now = self.clock()
            if device and node and node.get("kind") == "video":
                error = _video_input_error(device, node)
                if error:
                    raise ValueError(error)
                hint["identity"] = _camera_identity(topology, device, node, hint.get("identity"))
                # Отвечаем силой той личности, которую только что записали.
                confidence = _resolve_identity(topology, hint["identity"])[2]
            hint["port"] = known
            hint["confirmedAt"] = now
            hint.pop("disabled", None)
            previous = copy.deepcopy(self._data)
            self._data["hints"][role] = hint
            try:
                self._save_locked()
            except OSError:
                self._data = previous
                raise
            self._fast_hints = copy.deepcopy(self._data["hints"])
            return {"ok": True, "role": role, "confirmedAt": now,
                    "usbMatched": hint.get("identity") is not None, "confidence": confidence}

    def camera_role_confirmed(self, role: str) -> bool:
        """Conservative identity for recording orientation-dependent landmarks."""
        key = next((key for key, value in CAMERA_ROLES.items() if value == role), None)
        hints = self._fast_hints
        hint = hints.get("camera_" + str(key)) if key else None
        confirmed_at = hint.get("confirmedAt") if isinstance(hint, dict) else None
        if not _finite_number(confirmed_at) or not 0 < confirmed_at <= self.clock() + 2:
            return False
        topology = self._topology_data or {"devices": []}
        device, node, confidence = _resolve_identity(topology, hint.get("identity"))
        return bool(device and node and confidence == "serial")

    def records(self) -> tuple[dict, dict]:
        with self._lock:
            return copy.deepcopy(self._data["hints"]), copy.deepcopy(self._data["verified"])

    def remember(self, updates: dict[str, tuple[str, str]], topology: dict) -> None:
        """Persist only observations made by live drivers, not inferred hints."""
        now = self.clock()
        with self._lock:
            previous = copy.deepcopy(self._data)
            changed = False
            for role, (port, check) in updates.items():
                if role not in ROLES or not port:
                    continue
                device, node = _find_port(topology, port)
                candidate = {"port": port, "identity": _identity(device, node), "check": check, "verifiedAt": now}
                old = self._data["verified"].get(role) or {}
                old_at = old.get("verifiedAt")
                if (_finite_number(old_at) and old.get("port") == port and old.get("identity") == candidate["identity"] and
                        old.get("check") == check and 0 <= now - old_at < 60):
                    continue
                self._data["verified"][role] = candidate
                changed = True
            if changed:
                try:
                    self._save_locked()
                except (OSError, ValueError, TypeError) as exc:
                    self._data = previous
                    self.error = "Не удалось сохранить реестр: " + str(exc)
        self._refresh_priorities(topology)

    def _refresh_priorities(self, topology: dict) -> None:
        # Called only by the inventory worker / hint request, never by the
        # motion dispatcher. Publish a completely new immutable snapshot.
        hints, verified = self.records()
        priorities: dict[str, frozenset[str]] = {}
        for role in (*('wheel_' + x for x in WHEELS), 'lidar'):
            priority: set[str] = set()
            for record in (hints.get(role), verified.get(role)):
                if not isinstance(record, dict):
                    continue
                device, node, _ = _resolve_identity(topology, record.get("identity"))
                if device and node and node.get("kind") == "serial":
                    priority.add(_real(node["path"]))
                # An exact existing name is still only a priority.
                port = record.get("port")
                if isinstance(port, str) and SERIAL_RE.fullmatch(port) and os.path.exists(port):
                    priority.add(_real(port))
            priorities[role] = frozenset(priority)
        self._fast_priorities = priorities

    def order_serial(self, ports: list[str], *, roles: tuple[str, ...] | None = None) -> list[str]:
        """Stable priority only: never add, remove, classify or authorize a port.

        This is called by the wheel dispatch thread, so it neither reads the
        registry file nor waits for inventory locks, sysfs, or disk fsync.
        """
        roles = roles or tuple(f"wheel_{x}" for x in WHEELS)
        published = self._fast_priorities
        priority = set().union(*(published.get(role, frozenset()) for role in roles))
        return sorted(ports, key=lambda path: 0 if _real(path) in priority else 1)

    def camera_target(self, role: str, default: str, *, refresh: bool = False, discover: bool = False) -> str:
        """Use the published topology by default, TTL for discovery, live sysfs before opening."""
        short = next((key for key, value in CAMERA_ROLES.items() if value == role), None)
        if not short:
            return default
        hints = self._fast_hints
        own = hints.get("camera_" + short)
        if isinstance(own, dict) and own.get("disabled"):
            return ""  # «Сброс» выключает камеру до нового назначения.
        if not default and not (isinstance(own, dict) and own.get("identity")):
            return ""  # No USB scan needed for an unassigned slot.
        topology = self.usb(refresh=refresh) if refresh or discover else (self._topology_data or {"devices": []})
        if isinstance(own, dict):
            device, node, confidence = _resolve_identity(topology, own.get("identity"))
            if device and node and node.get("kind") == "video":
                return "" if _video_input_error(device, node) else node["path"]
            # Камеру назначили раньше, чем она появилась в sysfs (или by-id ещё
            # не создан): сверять нечего, но если подсказка совпадает с портом
            # из настроек, это решение оператора, а не догадка. Такой путь
            # открываем; подтверждение всё равно потребует свежего кадра.
            if confidence == "unverified" and own.get("port"):
                assigned = _camera_assigned_port("camera_" + short)
                if not assigned or not default or not (_real(default) == _real(assigned) == _real(str(own["port"]))):
                    return ""
            else:
                return ""
        # A legacy/default path must not steal a hinted camera via its second
        # V4L2 interface. Otherwise retain existing behaviour for compatibility.
        if not default:
            return ""
        default_device, default_node = _find_port(topology, default)
        if not default_device and refresh and video_capture_capability(default) is False:
            return ""
        if default_device:
            if not default_node or default_node.get("kind") != "video" or _video_input_error(default_device, default_node):
                return ""
            for key, hint in hints.items():
                if not key.startswith("camera_") or not isinstance(hint, dict):
                    continue
                other, _, _ = _resolve_identity(topology, hint.get("identity"))
                if other and other.get("topology") == default_device.get("topology"):
                    return ""
        return default

    def snapshot(self, *, wheels: dict | None = None, cameras: list | None = None,
                 lidar: dict | None = None, bms: dict | None = None,
                 kinect: dict | None = None, refresh: bool = False) -> dict:
        """Combine producer snapshots. Missing/error snapshots are never cached as live."""
        now = self.clock()
        try:
            from .device_ports import ROLE_ENV as _manual_roles, role_port as _manual_port
            from .device_ports import wheel_ports as _manual_wheels
        except Exception:  # noqa: BLE001 — страница работает и без настроек
            _manual_roles, _manual_port = {}, lambda role: ""
            _manual_wheels = lambda: []
        topology = self.usb(refresh=refresh)
        hints, remembered = self.records()
        wheels = wheels if isinstance(wheels, dict) else {}
        lidar = lidar if isinstance(lidar, dict) else {}
        bms = bms if isinstance(bms, dict) else {}
        kinect = kinect if isinstance(kinect, dict) else {}
        motors_raw = wheels.get("motors") if isinstance(wheels.get("motors"), list) else []
        motors = {str(m.get("id")): m for m in motors_raw if isinstance(m, dict)}
        camera_map = {c.get("id"): c for c in (cameras if isinstance(cameras, list) else []) if isinstance(c, dict)}
        master = wheels.get("masterPort") if isinstance(wheels.get("masterPort"), dict) else {}
        entries, updates = [], {}

        def age(value: Any) -> float | None:
            return round(float(value), 2) if _finite_number(value) and value >= 0 else None

        def base(role: str) -> dict:
            hint = hints.get(role) if isinstance(hints.get(role), dict) else None
            prior = remembered.get(role) if isinstance(remembered.get(role), dict) else None
            match, match_node, confidence = _resolve_identity(topology, (hint or prior or {}).get("identity"))
            return {"id": role, "name": ROLE_TITLES[role], "status": "missing", "label": "Нет подтверждения",
                    "port": None, "usb": None, "ageS": None, "check": "Ожидание данных драйвера",
                    "detail": "", "hint": hint, "remembered": prior,
                    "rememberedMatch": {"port": (match_node or {}).get("path") or
                                        ("usb:" + match["topology"] if match else None),
                                        "confidence": confidence}}

        def connect(entry: dict, port: str | None) -> None:
            if not port:
                return
            entry["port"] = port
            device, _ = _find_port(topology, port)
            if device:
                entry["usb"] = {key: device.get(key) for key in
                                ("topology", "vidPid", "serial", "manufacturer", "product", "connection")}

        for key in WHEELS:
            role, motor = "wheel_" + key, motors.get(key) or {}
            item = base(role)
            # Only MasterSource auto mode supplies confirmed, fresh CRC role/port.
            telemetry_age = age(motor.get("telemetryAgeS"))
            firmware = motor.get("firmware")
            port = (motor.get("port") if master.get("auto") is True and motor.get("online") is True and
                    isinstance(firmware, int) and not isinstance(firmware, bool) and firmware >= 22 and
                    telemetry_age is not None and telemetry_age < 1 else None)
            if port:
                # The source itself suppresses port on identity faults. A
                # separate unknown USB candidate may still block readiness.
                connect(item, port)
                item.update(status="verified", label="Связь подтверждена", ageS=age(motor.get("telemetryAgeS")),
                            check="Свежая телеметрия fw22+ с CRC и ID колеса")
                updates[role] = (port, item["check"])
            elif master.get("error"):
                item.update(status="conflict", label="Ошибка поиска", detail=str(master["error"]),
                            check="Порт не назначается до устранения ошибки")
            elif not master.get("auto"):
                item["detail"] = "Нужен бортовой автоматический источник колёс master."
            else:
                item["detail"] = "Порт ещё не подтвердил роль свежей телеметрией."
            entries.append(item)

        for key in WHEELS:
            role, cam = "camera_" + key, camera_map.get(CAMERA_IDS[key]) or {}
            item = base(role)
            item["configuredPort"] = cam.get("device") or None
            port = cam.get("openedPath")
            target = self.camera_target(CAMERA_ROLES[key], str(cam.get("device") or "")) if cam else ""
            frame_age = age(cam.get("frameAgeS"))
            frame_ok = frame_age is not None and frame_age < 2 and cam.get("frameSource") == "capture"
            if frame_ok and port and target and _real(str(port)) == _real(target):
                connect(item, str(port))
            else:
                port = None
            hint = hints.get(role)
            _, _, confidence = _resolve_identity(topology, (hint or {}).get("identity"))
            if frame_ok and port:
                # Порт из .env — назначение оператора. Кадр с него можно
                # подтвердить даже когда sysfs ещё не показал USB-путь.
                assigned_port = str((hint or {}).get("port") or _camera_assigned_port(role) or "")
                port_matches = bool(assigned_port and _real(assigned_port) == _real(str(port)))
                confirmed_at = hint.get("confirmedAt") if isinstance(hint, dict) else None
                confirmed = _finite_number(confirmed_at) and 0 < confirmed_at <= now + 2
                verified_role = confirmed and confidence == "serial"
                if verified_role:
                    label = "Кадры · роль подтверждена"
                elif confirmed:
                    label = "Кадры · подтверждено оператором"
                else:
                    label = "Кадры идут · роль проверить"
                item.update(status="verified" if verified_role else "warning", label=label,
                            ageS=frame_age, check="Свежий кадр V4L2; направление подтверждает оператор",
                            canConfirm=bool(port_matches or confidence in {"serial", "socket"}))
                if not confirmed:
                    item["detail"] = ("Проверьте изображение и подтвердите расположение камеры."
                                      if port_matches else
                                      "Кадры идут, но не с назначенного порта: укажите порт этой камеры.")
                elif confidence == "socket":
                    item["detail"] = "Совпало гнездо и модель, но одинаковые камеры могли поменять местами."
                elif confirmed_at and not (hint or {}).get("identity"):
                    item["detail"] = ("Оператор подтвердил расположение; USB-путь ещё не сверен — "
                                      "проверьте кабель и подтвердите после переподключения.")
                else:
                    item["detail"] = "Совпал уникальный USB-серийный номер; расположение ранее подтвердил оператор."
                if cam.get("captureMode"):
                    item["detail"] += (f" Запрос: {cam['captureMode']}. Кадр: {cam['width']}×{cam['height']};"
                                       f" получено JPEG: {cam.get('framesReceived', 0)}.")
                if cam.get("darkFrame") is True:
                    item["detail"] += " Кадр приходит, но тёмный: проверьте объектив, свет и экспозицию."
                if verified_role:
                    updates[role] = (str(port), item["check"])
            elif cam.get("frameSource") == "external" and frame_age is not None and frame_age < 2:
                item.update(status="warning", label="Внешний кадр", ageS=frame_age,
                            check="Внешний поток не подтверждает USB-камеру")
            elif hint and not target:
                item.update(status="warning", label="Камера отключена" if hint.get("disabled") else "Подсказка не совпала",
                            port=None, usb=None,
                            detail="Укажите порт и проверьте изображение." if hint.get("disabled") else
                                   "Камера не открыта: проверьте порт и укажите её снова.")
            else:
                item["detail"] = str(cam.get("captureError") or "Нет свежих кадров. Проверьте камеру, драйвер и права доступа.")
            if cam and not frame_ok and not target and not (hint or {}).get("disabled"):
                selected, node = _find_port(topology, str((hint or {}).get("port") or cam.get("device") or ""))
                if selected and node and node.get("kind") == "video":
                    error = _video_input_error(selected, node)
                    if error:
                        item.update(status="warning", label="Проверьте видеовход", detail=error)
            entries.append(item)

        item = base("lidar")
        detected = lidar.get("detected") if isinstance(lidar.get("detected"), dict) else {}
        # ROS topic may come from a different host; detected serial path is not
        # bound to that topic. Only show an actual serial producer's port.
        source = str(lidar.get("source") or "")
        port = detected.get("port") if source.startswith("serial:") else None
        scan_age = age(lidar.get("age_s"))
        if (lidar.get("scan_trusted") is True and lidar.get("connected") is True and
                scan_age is not None and scan_age < 1.0 and (source == "ros" or source.startswith("serial:"))):
            connect(item, str(port) if port else None)
            item.update(status="verified", label="Свежий скан", ageS=age(lidar.get("age_s")),
                        check="Свежий скан от драйвера " + source,
                        detail="Порт ROS не подтверждён" if not port else "")
            if port:
                updates["lidar"] = (str(port), item["check"])
            elif source == "ros":
                ros = lidar.get("ros") if isinstance(lidar.get("ros"), dict) else {}
                supervisor = ros.get("supervisor") if isinstance(ros.get("supervisor"), dict) else {}
                reported = supervisor.get("port")
                if (supervisor.get("backend") == "zapret_lidar" and isinstance(reported, str)
                        and SERIAL_RE.fullmatch(reported)):
                    item["reportedPort"] = reported
                    reported_usb, _ = _find_port(topology, reported)
                    if reported_usb:
                        item["usbCandidate"] = {k: reported_usb.get(k) for k in
                                                ("topology", "vidPid", "product", "connection")}
                        updates["lidar"] = (reported, "Порт сообщил ROS-супервизор; источник скана не привязан")
                    item["detail"] = "ROS-супервизор сообщает порт %s; связь порта с топиком не доказана." % reported
        else:
            ros = lidar.get("ros") if isinstance(lidar.get("ros"), dict) else {}
            supervisor = ros.get("supervisor") if isinstance(ros.get("supervisor"), dict) else {}
            reasons = [str(lidar.get("reason") or "Нет свежего проверенного скана.")]
            if supervisor.get("state"):
                reasons.append("ROS: " + str(supervisor["state"]))
            if supervisor.get("reason") and str(supervisor["reason"]) not in reasons:
                reasons.append(str(supervisor["reason"]))
            if supervisor.get("hint") and str(supervisor["hint"]) not in reasons:
                reasons.append(str(supervisor["hint"]))
            item["detail"] = " · ".join(reasons)
        entries.append(item)

        item = base("kinect")
        live = kinect.get("connected") is True
        stamp = kinect.get("lastStamp")
        spec = kinect.get("spec") if isinstance(kinect.get("spec"), dict) else {}
        raw_limit = spec.get("max_age_s", 1.5)
        limit = float(raw_limit) if _finite_number(raw_limit) and raw_limit > 0 else 1.5
        capture_age = now - stamp if _finite_number(stamp) else None
        fresh_capture = capture_age is not None and 0 <= capture_age <= limit
        hint = hints.get("kinect")
        configured_port = str(_manual_port("kinect") or "")
        item["configuredPort"] = configured_port or None
        capture_source = str(kinect.get("captureSource") or "unknown")
        capture_port = str(kinect.get("capturePort") or "")
        item["captureSource"] = capture_source
        item["capturePort"] = capture_port or None
        selected_device, _ = _find_port(topology, configured_port) if configured_port else (None, None)
        selected_topology = ((configured_port[4:] if configured_port.startswith("usb:") else
                              selected_device.get("topology") if selected_device else ""))
        capture_topology = capture_port[4:] if capture_port.startswith("usb:") else ""
        bound_to_selection = bool(capture_source == "freenect" and selected_topology and
                                  capture_topology == selected_topology)
        verified_capture = live and fresh_capture and bound_to_selection
        if verified_capture:
            check = "Свежий кадр libfreenect с выбранной USB-топологии"
            connect(item, capture_port)
            item.update(status="verified", label="Кадры · выбранный Kinect", ageS=age(kinect.get("ageS")),
                        check=check, detail="capturePort совпадает с назначенным NUI Camera.")
            updates["kinect"] = (capture_port, check)
        elif live and fresh_capture:
            item.update(status="warning", label="Кадры глубины идут", ageS=age(kinect.get("ageS")),
                        check="Кадр свежий, но источник не подтверждён выбранным USB-портом",
                        detail="Проверьте freenect, captureSource, capturePort и назначение во вкладке «Устройства».")
        elif live:
            item.update(status="warning", label="Кадр устарел или время неизвестно",
                        check="Время захвата не подтверждает свежесть")
        else:
            drivers = kinect.get("drivers") or {}
            backends = drivers.get("backends") or {}
            if kinect.get("error"):
                item["detail"] = "Нет кадров Kinect: " + str(kinect["error"])
            elif backends.get("freenect") is False:
                item["detail"] = "Нет кадров: в Python робота не найден freenect. Установите драйвер и PyUSB по requirements-kinect.txt."
            elif drivers.get("pyusb") is False:
                item["detail"] = "Нет кадров: в Python робота не найден PyUSB, нужный для выбора Kinect. См. requirements-kinect.txt."
            else:
                item["detail"] = "Нет свежих кадров глубины; проверьте питание, USB-права и журнал публикатора Kinect."
        kd, _, _ = _resolve_identity(topology, (hint or {}).get("identity"))
        candidates = [d for d in topology.get("devices", []) if d.get("vidPid") in KINECT_CAMERA_IDS]
        if not hint and len(candidates) == 1:
            kd = candidates[0]
        if kd:
            item["usbCandidate"] = {k: kd.get(k) for k in ("topology", "vidPid", "product", "connection")}
            if item["status"] == "missing":
                item.update(status="warning", label="USB-кандидат · нет кадров")
            if kd.get("vidPid") in KINECT_CAMERA_IDS and not verified_capture:
                updates["kinect"] = ("usb:" + kd["topology"], "USB-кандидат Kinect; источник кадров не подтверждён")
        elif len(candidates) > 1 and not hint and not verified_capture:
            item.update(status="conflict", label="Несколько Kinect USB", detail="Выберите устройство; источник потока должен совпасть с выбранным портом.")
        entries.append(item)

        item = base("bms")
        port = bms.get("port")
        if port:
            # The selected port is configuration until a fresh JBD response.
            item["configuredPort"] = str(port)
        bms_age = age(bms.get("ageS"))
        if bms.get("connected") is True and port and bms_age is not None and bms_age <= 5.0:
            connect(item, str(port))
            item.update(status="verified", label="Данные BMS получены", ageS=age(bms.get("ageS")),
                        check="Свежий ответ JBD на вручную выбранном порту",
                        detail=str(bms.get("reason") or ""))
            updates["bms"] = (str(port), item["check"])
        else:
            item["detail"] = str(bms.get("reason") or "Порт BMS выбирается вручную на экране АКБ.")
        entries.append(item)

        item = base("printer")
        hint = hints.get("printer")
        printer_candidates = [d for d in topology.get("devices", []) if d.get("printerClass")]
        selected, selected_node, _ = _resolve_identity(topology, (hint or {}).get("identity"))
        printer = selected if selected and selected.get("printerClass") else (
            printer_candidates[0] if len(printer_candidates) == 1 and not hint else None)
        if selected and selected_node and selected_node.get("kind") == "serial":
            # A USB-UART only identifies its adapter, not the peripheral on
            # its wires. A hint is never proof of a printer or permission.
            item["usb"] = {k: selected.get(k) for k in
                           ("topology", "vidPid", "serial", "manufacturer", "product", "connection")}
            item.update(port=selected_node.get("path"), status="warning", label="USB-UART · подсказка",
                        check="Адаптер совпал; принтер и печать не проверены",
                        detail="Физически проверьте подключение и подтвердите порт в настройках печати на странице АКБ.")
        elif printer:
            item["usb"] = {k: printer.get(k) for k in
                           ("topology", "vidPid", "serial", "manufacturer", "product", "connection")}
            lp = next((n["path"] for n in printer["nodes"] if n["kind"] == "printer"), None)
            item.update(port=lp or printer.get("busPath") or "usb:" + printer["topology"], status="warning",
                        label="USB-класс принтера", check="Только USB-дескриптор, печать не проверена",
                        detail="Нужны модель, интерфейс и драйвер; тестовые команды не отправлялись.")
            updates["printer"] = (item["port"], item["check"])
        elif len(printer_candidates) > 1:
            item.update(status="conflict", label="Несколько принтеров", detail="Укажите нужное USB-устройство.")
        else:
            item["detail"] = "Принтер не распознан по USB-классу; модель и способ подключения неизвестны."
        entries.append(item)

        # Ручное назначение видно на карточке отдельно от подтверждения:
        # сохранённый путь — решение оператора, а не доказательство типа.
        for item in entries:
            if item["id"] in _manual_roles:
                item["assignedPort"] = _manual_port(item["id"]) or None
        wheels_manual = [port for port in _manual_wheels() if port]

        self.remember(updates, topology)
        # Expose candidate lists, never as proof or a whitelist. Suppress hubs
        # and root controllers; one USB device may have many V4L2 interfaces.
        from .device_ports import _mark_owners, _serial_options, _usb_options, _video_options
        options = {"serial": _mark_owners(_serial_options(topology)), "video": [o for o in _video_options(topology, include_unlisted=False)
                                           if not o.get("kinect")],
                   "usb": _usb_options(topology), "printer": []}
        for device in topology.get("devices", []):
            if device.get("printerClass") and not device.get("isHub") and TOPOLOGY_RE.fullmatch(device.get("topology", "")):
                usb = {"port": "usb:" + device["topology"], "name": device.get("product") or "USB-устройство",
                       "connection": device.get("connection"), "vidPid": device.get("vidPid")}
                options["printer"].append(usb)
            for node in device.get("nodes", []):
                if node["kind"] != "printer":
                    continue
                option = {"port": node["path"], "name": node.get("name") or device.get("product") or node["kind"],
                          "connection": device.get("connection"), "vidPid": device.get("vidPid"),
                          "aliases": node.get("aliases", []), "topology": device["topology"],
                          "index": node.get("index", "")}
                options[node["kind"]].append(option)
        return {"ok": True, "generatedAt": now, "usbAvailable": bool(topology.get("available")),
                "storageError": self.error or None, "devices": entries, "options": options,
                "wheelDiscovery": {"ready": bool(master.get("ready")), "error": master.get("error"),
                                   "manual": True, "manualPorts": wheels_manual,
                                   "unclassified": master.get("unclassified") or [],
                                   "excluded": master.get("excluded") or [],
                                   "candidates": master.get("candidates") or []}}
