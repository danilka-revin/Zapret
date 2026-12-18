"""Модуль датчиков робота: разбор кадров и USB-клиент бортового экрана.

Плата (``firmware/sensor_module``) отвечает за свет, замок двери, карты
доступа и компас. Сервер ничего из этого не вычисляет — он только
показывает состояние и отправляет команды, а безопасное состояние держит
прошивка (после сброса реле выключены, замок закрыт).

Протокол — ASCII-строки 115200 с CRC-16/Modbus в конце, как у колёс:

* ``@S``    — телеметрия, 5 Гц;
* ``@CARD`` — приложили карту (пускать или нет, роль и что сделано);
* ``@CARDINFO`` — список запомненных карт с ролями (ответ на ``card list``);
* ``@EVT``  — замок и окно погрузки;
* ``@ACK``  — ответ на команду;
* ``#``     — сообщение для человека, в журнал.

Карты доступа хранятся в EEPROM платы вместе с ролью: администратор открывает
отсек в любой момент, пользователь — только пока сервер открыл окно погрузки
или выгрузки (``cargo=``). Прикладывание карты переключает отсек: открыт →
закрыт, закрыт → открыт и держится до следующей карты.

Строка без верного CRC отбрасывается: порча линии не должна превращаться в
«дверь открыта» или «свет включён». CRC не является защитой от подмены —
это только контроль целостности.
"""

from __future__ import annotations

import re
import threading
import time
from typing import Any, Callable, Iterable

#: Текущая версия протокола платы (поле ``fw=``).
#: 2 — в телеметрии появилось поле ``strip`` (лента светодиодов подключена).
#: 3 — роли карт, переключение отсека картой, окно погрузки (``cargo=``) и
#:     машинный список карт ``@CARDINFO``.
#: 4 — концевик отсека убран (D8 не подключён): нет поля ``door=`` и кадра
#:     ``kind=door``, запрета движения по двери тоже нет.
#: 5 — физический концевик D42 (doorclosed=), UID до 10 байт.
#: 6 — GY-87 лицом вверх, оси x/y/z без переворота.
SENSOR_PROTOCOL = 6
# D8 из fw3 — не датчик D42; для старых плат положение двери неизвестно.
SENSOR_PROTOCOLS = (3, 4, 5, 6)

TELEMETRY_PREFIX = "@S "
CARD_PREFIX = "@CARD "
CARDINFO_PREFIX = "@CARDINFO "
#: Роли карт: администратор открывает отсек всегда, пользователь — только в
#: окно погрузки/выгрузки.
CARD_ROLES = ("admin", "user")
ROLE_TITLES = {"admin": "администратор", "user": "пользователь", "none": "нет"}
#: Что сделала плата по карте (поле ``act=``).
CARD_ACTIONS = ("open", "close", "enroll", "deny", "none")
#: Почему отказано (поле ``why=``).
CARD_REASONS = {
    "none": "нет",
    "unknown": "карта не записана",
    "cargo": "нет окна погрузки или выгрузки",
    "full": "список карт заполнен",
}
#: Окно погрузки/выгрузки (поле кадра ``cargo=``). В публичном снимке оно
#: называется ``windowKind``: «cargo» на экране — про грузовой отсек кейса,
#: и смешивать эти понятия нельзя.
WINDOW_STATES = {0: "none", 1: "load", 2: "unload"}
WINDOW_TITLES = {"none": "нет", "load": "погрузка", "unload": "выгрузка"}
CARGO_MAX_MINUTES = 240
EVENT_PREFIX = "@EVT "
ACK_PREFIX = "@ACK "
NOTE_PREFIX = "#"

#: Биты ошибок в поле ``err=`` — те же значения, что в прошивке.
ERROR_BITS: tuple[tuple[int, str], ...] = (
    (1 << 0, "MPU6050"),
    (1 << 1, "HMC5883L"),
    (1 << 2, "BMP180"),
    (1 << 3, "RC522"),
    (1 << 4, "EEPROM"),
    (1 << 5, "замок"),
    (1 << 6, "шина I²C"),
)

#: Свет: имя → бит поля ``light=``. Реле: head, stop, left, right; dim — лента.
LIGHT_BITS: dict[str, int] = {
    "head": 1 << 0,
    "stop": 1 << 1,
    "left": 1 << 2,
    "right": 1 << 3,
    "dim": 1 << 4,
}

#: Последнее событие RFID (поле ``rfid=``).
RFID_STATES: dict[int, str] = {
    0: "none",
    1: "granted",
    2: "denied",
    3: "enrolled",
    4: "deleted",
}

UID_RE = re.compile(r"(?:[0-9a-fA-F]{8}|[0-9a-fA-F]{14}|[0-9a-fA-F]{20})")
KEY_RE = re.compile(r"([a-z]+)=(\S+)")
TELEMETRY_FIELDS = (
    "fw", "hdg", "pitch", "roll", "gz", "press", "temp", "alt",
    "lock", "light", "dim", "strip", "cargo", "rfid", "cards", "link", "err",
    "t",
)
#: Поля, которые появились позже и потому необязательны: старую прошивку не
#: прошивают одновременно с обновлением сервера, и кадр без них — норма.
OPTIONAL_TELEMETRY_FIELDS = ("nleds", "warn", "rfid_on")
#: Биты необязательного поля warn= (не ошибки датчиков, а предупреждения).
WARNING_BITS = ((1 << 0, "замок открыт слишком долго"),)
#: Сколько диодов ждём в ленте внизу рамы. Прошивка сообщает своё число, а
#: расхождение с этим значением — повод показать предупреждение, а не молчать.
STRIP_LEDS_EXPECTED = 73
#: Режимы ленты: команда strip <mode>. auto — стопы/поворотники/пол,
#: floor — только подсветка пола, wave — бегущая волна, off — погашено.
STRIP_MODES = ("auto", "off", "floor", "wave")

#: Пределы физических углов: pitch ограничен ±90°, roll из atan2 — ±180°.
#: Кадр за ними считаем испорченным, а не просто странным.
HEADING_RANGE = (0, 35999)
PITCH_RANGE = (-9001, 9001)
# atan2(ay, az) возвращает крен во всём диапазоне [-180°, 180°].
ROLL_RANGE = (-18000, 18000)
STALE_AFTER_S = 2.0
#: Команда с валидным @ACK подтверждает двустороннюю связь, даже если плата
#: временно не прислала пригодный для телеметрии @S.
ACK_CONNECTED_AFTER_S = 5.0
#: Меньше 10-секундного таймаута прошивки; ping не управляет приводами.
HEARTBEAT_INTERVAL_S = 3.0
MAX_SERIAL_LINE_BYTES = 4096


class SensorFrameError(ValueError):
    """Кадр не разобран: битый CRC, не тот набор полей или значения вне пределов."""


def crc16_modbus(text: str) -> int:
    """CRC-16/Modbus по ASCII-хвосту кадра — тот же расчёт, что на плате."""
    crc = 0xFFFF
    for byte in text.encode("ascii", "replace"):
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def split_checked(line: str) -> str:
    """Отделить полезную часть кадра от ``crc=`` и проверить CRC."""
    text = line.strip()
    if not text:
        raise SensorFrameError("пустая строка")
    head, _, crc_text = text.rpartition(" crc=")
    if not head or len(crc_text) != 4:
        raise SensorFrameError("нет поля crc=")
    try:
        expected = int(crc_text, 16)
    except ValueError as exc:
        raise SensorFrameError("crc не шестнадцатеричный") from exc
    actual = crc16_modbus(head)
    if actual != expected:
        raise SensorFrameError("CRC не сходится: %04X != %04X" % (expected, actual))
    return head


def _fields(head: str) -> dict[str, str]:
    return {key: value for key, value in KEY_RE.findall(head)}


def _int_optional(fields: dict[str, str], key: str) -> int | None:
    """Необязательное числовое поле: старая прошивка его ещё не присылает."""
    if key not in fields:
        return None
    return _int(fields, key)


def _int(fields: dict[str, str], key: str) -> int:
    value = fields.get(key)
    if value is None:
        raise SensorFrameError("нет поля %s=" % key)
    try:
        return int(value, 10)
    except ValueError as exc:
        raise SensorFrameError("поле %s= не число: %r" % (key, value)) from exc


def parse_telemetry(line: str) -> dict[str, Any]:
    """Разобрать кадр ``@S`` в словарь состояния (углы — в градусах)."""
    head = split_checked(line)
    if not head.startswith(TELEMETRY_PREFIX):
        raise SensorFrameError("это не телеметрия модуля датчиков")
    fields = _fields(head[len(TELEMETRY_PREFIX):])
    missing = [name for name in TELEMETRY_FIELDS if name not in fields]
    if missing:
        raise SensorFrameError("нет полей: %s" % ", ".join(missing))
    protocol = _int(fields, "fw")
    if protocol not in SENSOR_PROTOCOLS:
        raise SensorFrameError("версия протокола %d, сервер ждёт %s"
                               % (protocol, " или ".join(str(item) for item in SENSOR_PROTOCOLS)))
    closed = _int(fields, "doorclosed") if protocol >= 5 else None
    if closed not in (0, 1, None):
        raise SensorFrameError("doorclosed=%d вне пределов" % closed)
    heading = _int(fields, "hdg")
    # Старые fw3–6 печатали uint16-курс как signed int16: 32768…35999
    # превращался в -32768…-29537. CRC уже проверен; исправляем только
    # возможный диапазон переполнения, остальные отрицательные значения — ошибка.
    if -32768 <= heading <= -29537:
        heading += 65536
    pitch = _int(fields, "pitch")
    roll = _int(fields, "roll")
    if not HEADING_RANGE[0] <= heading <= HEADING_RANGE[1]:
        raise SensorFrameError("hdg вне пределов: %d" % heading)
    if not PITCH_RANGE[0] <= pitch <= PITCH_RANGE[1]:
        raise SensorFrameError("pitch вне пределов ±90°: %d" % pitch)
    if not ROLL_RANGE[0] <= roll <= ROLL_RANGE[1]:
        raise SensorFrameError("roll вне пределов ±180°: %d" % roll)
    mask = _int(fields, "light")
    if not 0 <= mask <= 0x1F:
        raise SensorFrameError("light вне пределов: %d" % mask)
    dim = _int(fields, "dim")
    if not 0 <= dim <= 255:
        raise SensorFrameError("dim вне пределов: %d" % dim)
    cards = _int(fields, "cards")
    if not 0 <= cards <= 12:
        raise SensorFrameError("cards вне пределов: %d" % cards)
    cargo_code = _int(fields, "cargo")
    if cargo_code not in WINDOW_STATES:
        raise SensorFrameError("cargo=%d неизвестен" % cargo_code)
    rfid_code = _int(fields, "rfid")
    if rfid_code not in RFID_STATES:
        raise SensorFrameError("rfid=%d неизвестен" % rfid_code)
    return {
        "protocol": protocol,
        "headingCd": heading,
        "heading": round(heading / 100.0, 2),
        "pitch": round(pitch / 100.0, 2),
        "roll": round(roll / 100.0, 2),
        "gyroZ": round(_int(fields, "gz") / 10.0, 1),
        "pressurePa": _int(fields, "press"),
        "pressureHpa": round(_int(fields, "press") / 100.0, 1),
        "temperatureC": round(_int(fields, "temp") / 10.0, 1),
        "altitudeM": round(_int(fields, "alt") / 100.0, 2),
        "lockOpen": _int(fields, "lock") == 1,
        "doorClosed": bool(closed) if closed is not None else None,
        "lightMask": mask,
        "lights": {name: bool(mask & bit) for name, bit in LIGHT_BITS.items()},
        "dim": dim,
        # Лента пока не подключена: прошивка сама сообщает strip=0, и экран
        # не должен обещать габаритов, которых физически нет.
        "stripEnabled": _int(fields, "strip") == 1,
        # Число диодов в ленте: 73 внизу рамы. Старая прошивка поля не присылает.
        # Число диодов в ленте (73 внизу рамы). Старая прошивка поля не шлёт.
        "stripLeds": (_int_optional(fields, "nleds")),
        # Окно погрузки/выгрузки: в нём карта пользователя тоже открывает отсек.
        "windowKind": WINDOW_STATES[cargo_code],
        "windowActive": cargo_code != 0,
        "rfid": RFID_STATES[rfid_code],
        "cards": cards,
        "linkOk": _int(fields, "link") == 1,
        "errorsMask": _int(fields, "err"),
        "errors": [name for bit, name in ERROR_BITS if _int(fields, "err") & bit],
        # Предупреждения: «замок открыт дольше 10 с». Старая прошивка поля не
        # шлёт — тогда warnMask=0, а не выдуманное предупреждение.
        # Включён ли считыватель карт: rfid off гасит антенну (проверка нагрева),
        # и экран должен говорить об этом прямо, а не показывать «карт нет».
        "rfidOn": (_int_optional(fields, "rfid_on") or 0) == 1
        if "rfid_on" in fields else None,
        "warnMask": _int_optional(fields, "warn") or 0,
        "warnings": [name for bit, name in WARNING_BITS if (_int_optional(fields, "warn") or 0) & bit],
        "uptimeMs": _int(fields, "t"),
    }


def parse_card(line: str) -> dict[str, Any]:
    """Разобрать кадр ``@CARD``: какую карту приложили и пустили ли её."""
    head = split_checked(line)
    if not head.startswith(CARD_PREFIX):
        raise SensorFrameError("это не событие карты")
    fields = _fields(head[len(CARD_PREFIX):])
    uid = fields.get("uid", "")
    if not UID_RE.fullmatch(uid):
        raise SensorFrameError("UID должен содержать 8, 14 или 20 hex-знаков: %r" % uid)
    verdict = _int(fields, "ok")
    if verdict not in (0, 1):
        raise SensorFrameError("ok=%d вне пределов" % verdict)
    role = fields.get("role", "none")
    if role not in ROLE_TITLES:
        raise SensorFrameError("role=%r неизвестна" % role)
    action = fields.get("act", "none")
    if action not in CARD_ACTIONS:
        raise SensorFrameError("act=%r неизвестно" % action)
    why = fields.get("why", "none")
    if why not in CARD_REASONS:
        raise SensorFrameError("why=%r неизвестна" % why)
    return {
        "uid": uid.upper(),
        "granted": verdict == 1,
        "role": role,
        "roleTitle": ROLE_TITLES[role],
        "action": action,
        "reason": why,
        "reasonTitle": CARD_REASONS[why],
        "cards": _int(fields, "cards"),
        "atMs": _int(fields, "t"),
    }


def parse_cardinfo(line: str) -> dict[str, Any]:
    """Разобрать кадр ``@CARDINFO``: карта с ролью или терминатор списка."""
    head = split_checked(line)
    if not head.startswith(CARDINFO_PREFIX):
        raise SensorFrameError("это не список карт")
    fields = _fields(head[len(CARDINFO_PREFIX):])
    total = _int(fields, "total")
    if not 0 <= total <= 12:
        raise SensorFrameError("всего карт вне пределов: %d" % total)
    if "end" in fields:
        return {"kind": "cardinfo", "end": True, "total": total,
                "atMs": _int(fields, "t")}
    uid = fields.get("uid", "")
    if not UID_RE.fullmatch(uid):
        raise SensorFrameError("UID должен содержать 8, 14 или 20 hex-знаков: %r" % uid)
    role = fields.get("role", "none")
    if role not in ROLE_TITLES:
        raise SensorFrameError("role=%r неизвестна" % role)
    index = _int(fields, "idx")
    if not 1 <= index <= total:
        raise SensorFrameError("idx вне пределов: %d" % index)
    return {
        "kind": "cardinfo", "end": False, "idx": index, "uid": uid.upper(),
        "role": role, "roleTitle": ROLE_TITLES[role], "total": total,
        "atMs": _int(fields, "t"),
    }


def parse_event(line: str) -> dict[str, Any]:
    """Разобрать кадр ``@EVT``: дверь, замок или окно погрузки."""
    head = split_checked(line)
    if not head.startswith(EVENT_PREFIX):
        raise SensorFrameError("это не событие платы")
    fields = _fields(head[len(EVENT_PREFIX):])
    kind = fields.get("kind", "")
    if kind == "cargo":
        state = fields.get("state", "")
        if state not in ("load", "unload", "end"):
            raise SensorFrameError("состояние окна погрузки: %r" % state)
        return {"event": "cargo", "state": state,
                "windowKind": "none" if state == "end" else state,
                "atMs": _int(fields, "t")}
    if kind != "lock":
        raise SensorFrameError("неизвестное событие: %r" % kind)
    opened = _int(fields, "open")
    if opened not in (0, 1):
        raise SensorFrameError("open=%d вне пределов" % opened)
    return {"event": kind, "open": opened == 1, "atMs": _int(fields, "t")}


def parse_ack(line: str) -> dict[str, Any]:
    """Разобрать кадр ``@ACK`` — подтверждение команды."""
    head = split_checked(line)
    if not head.startswith(ACK_PREFIX):
        raise SensorFrameError("это не подтверждение команды")
    fields = _fields(head[len(ACK_PREFIX):])
    name = fields.get("cmd", "")
    if not name:
        raise SensorFrameError("в подтверждении нет cmd=")
    verdict = _int(fields, "ok")
    if verdict not in (0, 1):
        raise SensorFrameError("ok=%d вне пределов" % verdict)
    return {
        "id": _int(fields, "id"),
        "cmd": name,
        "ok": verdict == 1,
        "atMs": _int(fields, "t"),
    }


def parse_line(line: str) -> dict[str, Any] | None:
    """Разобрать любую строку платы; ``None`` — это сообщение человеку."""
    text = line.strip()
    if not text:
        return None
    if text.startswith(NOTE_PREFIX):
        return {"kind": "note", "text": text[len(NOTE_PREFIX):].strip()}
    if text.startswith(TELEMETRY_PREFIX):
        return {"kind": "telemetry", **parse_telemetry(text)}
    if text.startswith(CARDINFO_PREFIX):
        return parse_cardinfo(text)
    if text.startswith(CARD_PREFIX):
        return {"kind": "card", **parse_card(text)}
    if text.startswith(EVENT_PREFIX):
        return {"kind": "event", **parse_event(text)}
    if text.startswith(ACK_PREFIX):
        return {"kind": "ack", **parse_ack(text)}
    raise SensorFrameError("неизвестный кадр: %r" % text[:32])


# ------------------------------- команды ------------------------------------
def command_light(name: str, on: bool) -> str:
    """``light head on`` и т.п. Имена проверяются: опечатка не должна дойти."""
    key = str(name).strip().lower()
    if key not in LIGHT_BITS:
        raise ValueError("неизвестный свет: %r" % name)
    return "light %s %s" % (key, "on" if on else "off")


def command_lights_all(on: bool) -> str:
    return "light all %s" % ("on" if on else "off")


def command_strip_mode(mode: str) -> str:
    """``strip auto|off|floor|wave``: опечатка не должна дойти до платы."""
    key = str(mode or "").strip().lower()
    if key not in STRIP_MODES:
        raise ValueError("неизвестный режим ленты: %r (нужно %s)"
                         % (mode, ", ".join(STRIP_MODES)))
    return "strip %s" % key


def command_buzz() -> str:
    """``buzz``: короткий сигнал зуммера для проверки кнопкой на экране."""
    return "buzz"


def command_dim(level: int) -> str:
    value = int(level)
    if not 0 <= value <= 255:
        raise ValueError("яркость вне 0…255: %r" % level)
    return "dim %d" % value


def command_lock(open_: bool, seconds: float | None = None, *, hold: bool = False) -> str:
    """``lock close`` | ``lock hold`` | ``lock open [1…10]``.

    ``hold`` — открыть и держать, пока не закроют картой или командой close.
    """
    if hold:
        return "lock hold"
    if not open_:
        return "lock close"
    if seconds is None:
        return "lock open"
    value = int(round(float(seconds)))
    if not 1 <= value <= 10:
        raise ValueError("замок открывается на 1…10 с, а не %r" % seconds)
    return "lock open %d" % value


def _role(value: str | None) -> str:
    role = str(value or "user").strip().lower()
    if role not in CARD_ROLES:
        raise ValueError("роль карты — admin или user, а не %r" % value)
    return role


def command_card(action: str, uid: str | None = None, role: str | None = None) -> str:
    key = str(action).strip().lower()
    if key == "list":
        return "card list"
    if key == "learn":
        return "card learn %s" % _role(role)
    if key == "clear":
        return "card clear"
    if key not in ("add", "del", "role"):
        raise ValueError("неизвестное действие с картами: %r" % action)
    text = str(uid or "").strip()
    if not UID_RE.fullmatch(text):
        raise ValueError("UID карты — 8, 14 или 20 hex-знаков: %r" % uid)
    if key == "del":
        return "card del %s" % text.upper()
    return "card %s %s %s" % (key, text.upper(), _role(role))


def command_cargo(kind: str, minutes: int | None = None) -> str:
    """Окно погрузки/выгрузки: ``cargo load|unload [минуты]`` или ``cargo end``."""
    key = str(kind or "").strip().lower()
    if key in ("end", "stop", "none"):
        return "cargo end"
    if key not in ("load", "unload"):
        raise ValueError("окно погрузки — load, unload или end, а не %r" % kind)
    if minutes is None:
        return "cargo %s" % key
    value = int(minutes)
    if not 1 <= value <= CARGO_MAX_MINUTES:
        raise ValueError("окно погрузки — 1…%d минут, а не %r" % (CARGO_MAX_MINUTES, minutes))
    return "cargo %s %d" % (key, value)


def command_rfid(on: bool | None) -> str:
    """``rfid on|off`` — включить/выключить считыватель; без аргумента — состояние.

    Выключение гасит передатчик и приёмник: так проверяют нагрев RC522 и так
    плата работает на стоянке, когда карты не нужны.
    """
    if on is None:
        return "rfid"
    return "rfid on" if on else "rfid off"


def command_mag(action: str) -> str:
    key = str(action).strip().lower()
    if key not in ("start", "stop", "reset"):
        raise ValueError("неизвестная калибровка компаса: %r" % action)
    return "mag cal %s" % key


# -------------------------------- клиент ------------------------------------
class SensorModule:
    """Чтение платы по USB и очередь команд. Поток — демон, закрывается stop()."""

    def __init__(self, port: str, baudrate: int = 115200,
                 serial_factory: Callable[..., Any] | None = None,
                 clock: Callable[[], float] = time.monotonic,
                 log: Callable[[str], None] | None = None) -> None:
        self.port = port
        self.baudrate = baudrate
        self._serial_factory = serial_factory
        self._clock = clock
        self._log = log or (lambda message: None)
        self._serial = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._state: dict[str, Any] | None = None
        self._state_at: float = 0.0
        self._events: list[dict[str, Any]] = []
        self._frames = 0
        self._bad_frames = 0
        self._error: str | None = None
        self._telemetry_error: str | None = None
        self._transport_failed = False
        self._telemetry_epoch_valid = True
        self._last_ack: dict[str, Any] | None = None
        self._last_ack_at: float | None = None
        self._last_card: dict[str, Any] | None = None
        self._recent_cards: list[dict[str, Any]] = []  # приложения, а не права доступа
        #: Список карт с ролями: собирается из кадров @CARDINFO на команду list.
        self._card_list: list[dict[str, Any]] = []
        self._card_list_open = False
        self._card_list_known = False

    # --- жизненный цикл ---
    def open(self) -> None:
        if self._serial_factory is None:
            import serial  # noqa: PLC0415 — pyserial нужен только на железе

            self._serial_factory = serial.Serial
        with self._lock:
            if self._serial is not None:
                return
            self._serial = self._serial_factory(
                self.port, self.baudrate, timeout=0.2, write_timeout=0.5,
            )
            self._error = None

    def start(self) -> "SensorModule":
        if self._thread is not None and self._thread.is_alive():
            return self
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="sensor-module", daemon=True)
        self._thread.start()
        return self

    def stop(self) -> None:
        self._stop.set()
        thread, self._thread = self._thread, None
        if thread is not None:
            thread.join(timeout=2.0)
        with self._lock:
            serial_port, self._serial = self._serial, None
        if serial_port is not None:
            try:
                serial_port.close()
            except Exception:  # noqa: BLE001 — порт мог отвалиться сам
                pass

    # --- поток ---
    def _run(self) -> None:
        pending = bytearray()
        discarding = False
        last_ping: float | None = None
        while not self._stop.is_set():
            port = None
            try:
                self.open()
                port = self._serial
                if port is None:
                    self._stop.wait(0.5)
                    continue
                now = self._clock()
                if last_ping is None or now - last_ping >= HEARTBEAT_INTERVAL_S:
                    self.send("ping")
                    last_ping = now
                # pySerial.readline() может вернуть часть строки по таймауту.
                # CRC проверяется только после полного разделителя строки.
                chunk = port.readline()
                if chunk:
                    for part in chunk.splitlines(keepends=True):
                        ended = part.endswith(b"\n")
                        if not discarding:
                            pending.extend(part)
                            if len(pending) > MAX_SERIAL_LINE_BYTES:
                                pending.clear()
                                discarding = True
                        if ended:
                            if not discarding:
                                self.feed(pending.decode("utf-8", "replace"))
                            pending.clear()
                            discarding = False
                    continue
                self._stop.wait(0.01)
            except Exception as exc:  # noqa: BLE001 — обрыв USB не должен ронять экран
                self._disconnect(port, exc)
                pending.clear()
                discarding = False
                last_ping = None
                self._stop.wait(1.0)

    def _disconnect(self, port: Any, exc: Exception) -> None:
        with self._lock:
            # Не закрывать новый порт, открытый другим потоком после ошибки.
            if (port is not None and self._serial is not port) or (port is None and self._serial is not None):
                return
            dead, self._serial = self._serial, None
            self._transport_failed = True
            self._telemetry_epoch_valid = False
            self._last_ack_at = None
            self._error = str(exc) or exc.__class__.__name__
            error = self._error
        self._log("модуль датчиков: %s" % error)
        if dead is not None:
            try:
                dead.close()
            except Exception:  # noqa: BLE001
                pass

    def feed(self, line: str) -> dict[str, Any] | None:
        """Обработать одну строку платы. Возвращает разобранный кадр или None."""
        try:
            frame = parse_line(line)
        except SensorFrameError as exc:
            with self._lock:
                self._bad_frames += 1
                self._error = str(exc)
                if line.strip().startswith(TELEMETRY_PREFIX):
                    self._telemetry_error = str(exc)
            return None
        if frame is None:
            return None
        with self._lock:
            self._frames += 1
            now = self._clock()
            if frame["kind"] in ("telemetry", "ack"):
                self._transport_failed = False
                self._error = None
            if frame["kind"] == "telemetry":
                self._telemetry_error = None
                self._telemetry_epoch_valid = True
                self._state = frame
                self._state_at = now
            elif frame["kind"] == "card":
                self._last_card = frame
                self._recent_cards.append(frame)
                del self._recent_cards[:-20]
                self._push_event(frame)
            elif frame["kind"] == "event":
                self._push_event(frame)
            elif frame["kind"] == "cardinfo":
                # Плата сама выдаёт список при загрузке, после записи и по list.
                # Не выдаём неполную серию (например, потерянный idx) за полный список.
                if frame.get("end"):
                    if frame["total"] == 0:
                        self._card_list = []
                        self._card_list_known = True
                    else:
                        self._card_list_known = (self._card_list_open and
                                                 len(self._card_list) == frame["total"])
                    self._card_list_open = False
                else:
                    if frame["idx"] == 1:
                        self._card_list = []
                        self._card_list_open = True
                    self._card_list_known = False
                    if self._card_list_open and frame["idx"] == len(self._card_list) + 1:
                        self._card_list.append({key: frame[key] for key in
                                                ("uid", "role", "roleTitle", "idx")})
                    else:
                        self._card_list_open = False
            elif frame["kind"] == "ack":
                self._last_ack = frame
                self._last_ack_at = now
                if frame.get("cmd") != "ping":
                    self._push_event(frame)
            else:
                self._push_event(frame)
        return frame

    def _push_event(self, frame: dict[str, Any]) -> None:
        self._events.append(frame)
        del self._events[:-50]

    # --- команды ---
    def send(self, command: str) -> None:
        text = command.strip()
        if not text:
            raise ValueError("пустая команда")
        self.open()
        port = None
        try:
            with self._lock:
                port = self._serial
                if port is None:
                    raise RuntimeError("порт модуля датчиков не открыт")
                data = (text + "\r\n").encode("ascii")
                if port.write(data) != len(data):
                    raise OSError("команда записана в порт не полностью")
                # write() передаёт байты в драйвер с ограниченным таймаутом.
                # flush()/tcdrain может зависнуть на неисправном USB бесконечно
                # под общим lock и заблокировать состояние и команды.
        except Exception as exc:
            self._disconnect(port, exc)
            raise

    def light(self, name: str, on: bool) -> None:
        self.send(command_light(name, on))

    def lights_all(self, on: bool) -> None:
        self.send(command_lights_all(on))

    def buzz(self) -> None:
        self.send(command_buzz())

    def set_dim(self, level: int) -> None:
        self.send(command_dim(level))

    def strip_mode(self, mode: str) -> None:
        self.send(command_strip_mode(mode))

    def lock(self, open_: bool, seconds: float | None = None, *, hold: bool = False) -> None:
        self.send(command_lock(open_, seconds, hold=hold))

    def cargo(self, kind: str, minutes: int | None = None) -> None:
        self.send(command_cargo(kind, minutes))

    def cards(self) -> None:
        self.card("list")

    def card(self, action: str, uid: str | None = None, role: str | None = None) -> None:
        command = command_card(action, uid, role)
        if command == "card list":
            # Список собирается из кадров: старый не должен смешиваться с новым.
            with self._lock:
                self._card_list = []
                self._card_list_open = True
                self._card_list_known = False
        self.send(command)

    def rfid(self, on: bool | None = True) -> None:
        self.send(command_rfid(on))

    def mag_calibration(self, action: str) -> None:
        self.send(command_mag(action))

    # --- состояние ---
    def state(self) -> dict[str, Any]:
        """Снимок для экрана и API; безопасен, пока порт молчит."""
        with self._lock:
            frame = self._state
            now = self._clock()
            age = (now - self._state_at) if frame else None
            ack_age = (now - self._last_ack_at) if self._last_ack_at is not None else None
            telemetry_ok = (not self._transport_failed and self._telemetry_epoch_valid and
                            frame is not None and age is not None and age <= STALE_AFTER_S)
            ack_recent = not self._transport_failed and ack_age is not None and ack_age <= ACK_CONNECTED_AFTER_S
            snapshot = {
                "ok": telemetry_ok,
                "connected": telemetry_ok or ack_recent,
                "connectionSource": "telemetry" if telemetry_ok else "ack" if ack_recent else None,
                "lastAckAgeMs": int(ack_age * 1000) if ack_age is not None else None,
                "configured": True,
                "port": self.port,
                "protocol": frame["protocol"] if frame else SENSOR_PROTOCOL,
                "frames": self._frames,
                "badFrames": self._bad_frames,
                "error": self._error if self._transport_failed else (self._telemetry_error or self._error),
                "ageMs": int(age * 1000) if age is not None else None,
                "stale": age is not None and (self._transport_failed or not self._telemetry_epoch_valid or age > STALE_AFTER_S),
                "lastAck": dict(self._last_ack) if self._last_ack else None,
                "lastCard": dict(self._last_card) if self._last_card else None,
                "recentCards": [dict(item) for item in self._recent_cards],
                "cardList": [dict(item) for item in self._card_list],
                "cardListKnown": self._card_list_known and not self._card_list_open,
                "events": [dict(item) for item in self._events[-10:]],
            }
            if frame is None:
                snapshot.update({
                    "heading": None, "headingCd": None, "pitch": None, "roll": None,
                    "gyroZ": None, "pressurePa": None, "pressureHpa": None,
                    "temperatureC": None, "altitudeM": None,
                    "lockOpen": None, "lightMask": 0, "lights": {}, "dim": None,
                    "stripEnabled": False, "stripLeds": None,
                    "windowKind": "none", "windowActive": False,
                    "rfid": "none", "cards": 0, "linkOk": False, "errors": [],
                    "errorsMask": 0, "warnMask": 0, "warnings": [], "uptimeMs": None,
                    "rfidOn": None,
                })
            else:
                snapshot.update({key: value for key, value in frame.items() if key != "kind"})
            if not telemetry_ok:
                snapshot["doorClosed"] = None  # недавний ACK не измеряет концевик
            return snapshot

    def compass(self) -> dict[str, Any]:
        """Короткий снимок для карты лидара: курс и замок отсека."""
        state = self.state()
        valid = state["ok"] and state.get("protocol") == 6 and not (state.get("errorsMask", 0) & 3)
        return {
            "ok": valid,
            "heading": state["heading"] if valid else None,
            "pitch": state["pitch"] if valid else None,
            "roll": state["roll"] if valid else None,
            "port": state["port"],
            "ageMs": state["ageMs"],
            "stale": state["stale"],
            "lockOpen": state["lockOpen"],
            "stripEnabled": state["stripEnabled"],
            "stripLeds": state.get("stripLeds"),
            "windowKind": state["windowKind"],
            "errors": state["errors"],
            "warnings": state["warnings"],
        }


def sensor_port(env: dict[str, str] | None = None) -> str | None:
    """Порт модуля датчиков задаётся вручную: автопоиск USB выключен по правилам."""
    source = env if env is not None else __import__("os").environ
    value = (source.get("RC_SENSOR_PORT") or "").strip()
    return value or None


def open_sensor_module(env: dict[str, str] | None = None, *, clock: Callable[[], float] = time.monotonic,
                       serial_factory: Callable[..., Any] | None = None,
                       log: Callable[[str], None] | None = None) -> SensorModule | None:
    """Собрать клиент по ``RC_SENSOR_PORT``; без порта — ``None`` (демо нет)."""
    port = sensor_port(env)
    if not port:
        return None
    return SensorModule(port, serial_factory=serial_factory, clock=clock, log=log)


def note_texts(events: Iterable[dict[str, Any]]) -> list[str]:
    """Тексты сообщений платы из снимка — для журнала бортового экрана."""
    return [item["text"] for item in events if item.get("kind") == "note" and item.get("text")]
