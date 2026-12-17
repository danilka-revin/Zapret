#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
backend.py — сервер борта BULKA_v1: отдаёт экраны и данные любому браузеру.

Ничего не открывает и не показывает сам: робот лишь отвечает по сети, а
страницы смотрят в браузере — на дисплее робота, планшете или ноутбуке.
Один процесс отдаёт оба экрана и данные к ним:

    /                     → основной экран робота (main.html, киоск)
    /index.html, /console → инженерный пульт (index.html)
    /api/state            → состояние: двигатели, АКБ, груз, замок, связь
    /api/lock/open        → открыть грузовой отсек по PIN-коду
    /api/lock/close       → закрыть отсек
    /api/lock/pin         → сменить PIN-код
    /api/audit            → журнал доступа (аудит с хеш-цепочкой)
    /api/health           → проверка живости

Источники данных (выбираются автоматически или флагом):
    --source none     робот не подключён: все значения пустые (null), без демо;
    --source serial   реальные модули: кадры телеметрии 16 Б по /dev/ttyUSB*
                      (протокол: docs/SERIAL_PROTOCOL.md, CRC16/Modbus);
    --source master   два моторных модуля (по 2 колеса), по одному USB на
                      модуль: @TLM/@ID опознают, какое колесо на каком порту,
                      поворот адресный (w FL 12.5);
    --source ros      ROS 2 (rclpy): /modules/state, /battery, /cargo/lock.

Замок: PIN-код хранится как SHA-256(salt + pin) в gui/state/lock.json,
5 неудачных попыток → блокировка 30 с, каждое событие — в журнал аудита.
Реальный замок вызывается внешней командой:

    RUS_SLAM_LOCK_CMD='gpio write 7 1'   (open)   /  RUS_SLAM_LOCK_CMD_CLOSE  (close)

Примеры запуска:
    python3 gui/backend.py                          # только сервер (штатный режим)
    python3 gui/backend.py --source serial --ports /dev/ttyUSB0,/dev/ttyUSB1,/dev/ttyUSB2,/dev/ttyUSB3
    python3 gui/backend.py --source ros --pin 7232
    python3 gui/backend.py --kiosk                   # опция: дисплей на борту, браузер без рамок
    python3 gui/backend.py --open                    # опция: открыть страницу в браузере робота

Кто где смотрит:
    на роботе     http://127.0.0.1:8080/            основной экран
    планшет/ПК    http://<ip-робота>:8080/          основной экран (оператор, получатель)
    инженер       http://<ip-робота>:8080/console   инженерный пульт, удалённо
"""

import argparse
import hashlib
import json
import math
import os
import queue
import re
import secrets
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time
import webbrowser
from contextlib import contextmanager, nullcontext
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

ROOT = os.path.dirname(os.path.abspath(__file__))
STATE_DIR = os.path.join(ROOT, "state")
LOCK_FILE = os.path.join(STATE_DIR, "lock.json")
MAIN_PAGE = "/main.html"
CONSOLE_PAGE = "/index.html"

DEFAULT_PIN = "7232"
MAX_ATTEMPTS = 5
LOCK_MS = 30_000

# --- Протокол (docs/SERIAL_PROTOCOL.md) -------------------------------------
CMD_SYNC = (0xAA, 0x55)
TLM_SYNC = (0xBB, 0x44)
CMD_LEN, TLM_LEN = 10, 16
STATUS_ENABLED, STATUS_HOMED, STATUS_FAULT = 0x01, 0x02, 0x04
MODULE_NAMES = {1: "FL", 2: "FR", 3: "RL", 4: "RR"}
MODULE_TITLES = {
    "FL": "передний левый", "FR": "передний правый",
    "RL": "задний левый", "RR": "задний правый",
}
WHEEL_R_M = 0.127            # радиус колеса Xiaomi M365 Pro, м
#: Предел тяги в процентах — константа прошивки, а не настройка: 100 % шкалы.
#: Процент — это положение ручки на входе «P» драйвера ZS-Z11H: в прошивке его
#: ведёт библиотека Servo (значение write 0…180, 1 % = 1,8), как в проверенном
#: скетче с сервоприводом постоянного вращения. Плата присылает свой предел в
#: @TLM полем ``dmax=``; значение совпадает с DRIVE_MAX_PERCENT в
#: firmware/motor_wheel.
MAX_DRIVE_PERCENT = 100
#: Жёсткий потолок сервера: выше него тягу не пропустит ни экран, ни API, даже
#: если плата разрешила себе больше. 100 % — верх шкалы прошивки (значение 180).
DRIVE_ABS_MAX_PERCENT = 100
#: Прямое управление с бортового экрана (команда v, Servo.write без пересчёта).
DRIVE_DIRECT_MAX_VALUE = 150
DRIVE_DIRECT_FIRMWARE = 15
#: Активное удержание угла по энкодеру: команда ``ph 0|1`` и бит состояния
#: 0x8000 / поле ``ph=`` появились в fw24. Старые платы удержания не знают —
#: экран обязан показать «нужна прошивка», а не выдать выключенное за «выкл.».
ENC_HOLD_FIRMWARE = 24
# fw26 adds a separate calibrated A0 angle in centidegrees. The original
# `deg` remains the step counter used by motion/safety logic.
ENC_ANGLE_FIRMWARE = 26
ENC_ANGLE_UNAVAILABLE_C = 32767
ENC_HOLD_MAX_DEG = 15.0
#: Бит состояния @TLM/@F «удержание включено» (firmware/motor_wheel).
STATUS_ENC_HOLD = 0x8000
#: Разброс углов, при котором экран называет колёса ровными. Тягу он больше не
#: блокирует: ездить можно на любом угле (0° — прямо, 45° — краб, 90° — боком),
#: число осталось только для подсказки «колёса стоят ровно / под углом».
DRIVE_ANGLE_ALIGNMENT_DEG = 2.5
#: Драйвер колеса — RioRand ZS-Z11H. Servo на P задаётся напрямую; v16 читает
#: SC отдельно, только для показа. 90 переходов/оборот — типовое значение,
#: зависящее от мотора; проверять по фактическому колесу.
DRIVE_TACH_PPR = 90
#: Начиная с v16 SC отделён от исторических полей rpm/tach. С v17 счётчик
#: scCount явно используется манёврами, не включая старую одометрию.
SC_SEPARATE_FIELDS_FIRMWARE = 16
#: Границы значения Servo в промилле шкалы write: 0…180 отображается как
#: 0…1000. Поле duty в fw15 не измеряет физическую скважность на входе P;
#: вне диапазона — испорченный кадр телеметрии.
DRIVE_DUTY_MIN_PERMILLE = 0
DRIVE_DUTY_MAX_PERMILLE = 1000
#: Сколько импульсов тахометра бывает на оборот колеса — предел команды m ppr.
#: Драйверы дают и 1, и 60 импульсов: без этой настройки «об/мин» врали ровно
#: во столько раз (колесо делает оборот в секунду, а экран показывает 3600).
TACH_PPR_MAX = 1000
#: Потолок правдоподобия для поля ``hz=`` — сколько переходов «SC» в секунду
#: бывает на самом деле. Полный ход драйвера даёт ~700 имп/с; всё, что выше
#: 20 000, — уже не телеметрия, а мусор в строке.
TACH_HZ_MAX = 20000

# Предел абсолютной команды поворота «w <модуль> <угол>». Одно число на весь
# стек: столько же в прошивке (STEER_LIMIT_DEG в firmware/motor_wheel),
# в robot_control/slam.py (STEERING_ANGLE_LIMIT_DEG) и в экранах
# (slam_gui/steer_presets.js → LIMIT_DEG). Механика позволяет больше — упор
# энкодера ±130°, программный предел хода STEER_TRAVEL_LIMIT_DEG = 125°,
# поэтому 100° безопасно: чистый боковой ход — это 90°, а дальше идёт запас
# на диагонали. Рассинхрон этих чисел и давал «кривое» руление: экран
# отправлял угол, который сервер или плата резали.
STEER_LIMIT_DEG = 100.0

# --- АКБ 12S3P LiFePO4 (совпадает с gui/console-core.js) --------------------
PACK = {
    "series": 12, "parallel": 3, "cellAh": 6.2,
    "nominalV": 38.4, "fullV": 43.8, "emptyV": 30.0,
    "capacityAh": 18.6, "capacityWh": 714.2,
    "internalR": 0.075, "bmsA": 60, "fuseA": 25,
    "lowV": 35.5, "criticalV": 33.5, "tempWarnC": 45, "tempMaxC": 60,
    "ocv": [(2.50, 0), (2.80, 3), (3.00, 7), (3.10, 10), (3.20, 15), (3.25, 30),
            (3.30, 50), (3.33, 70), (3.35, 85), (3.40, 95), (3.45, 98), (3.65, 100)],
}


# ============================================================================
# 1. Протокол обмена
# ============================================================================
def _wire_steer_angle(angle):
    """Keep hundredths where needed while preserving old one-decimal commands."""
    text = "%.2f" % angle
    return text[:-1] if text.endswith("0") else text


def crc16(data):
    """CRC16/Modbus (0xA001, init 0xFFFF). Эталон: b'123456789' → 0x4B37."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte & 0xFF
        for _ in range(8):
            crc = ((crc >> 1) ^ 0xA001) if (crc & 1) else (crc >> 1)
    return crc & 0xFFFF


def build_command(module_id, steer_cdeg=0, pwm=0, enable=False, home=False):
    """Кадр команды ПК → модуль, 10 байт."""
    steer = max(-32767, min(32767, int(round(steer_cdeg))))
    duty = max(-1000, min(1000, int(round(pwm))))
    flags = (0x01 if enable else 0) | (0x02 if home else 0)
    body = bytes([CMD_SYNC[0], CMD_SYNC[1], module_id & 0xFF]) + \
        struct.pack(">hh", steer, duty) + bytes([flags])
    crc = crc16(body)
    return body + struct.pack(">H", crc)


def parse_telemetry(frame):
    """Кадр телеметрии 16 Б → dict, либо None (длина/синхро/CRC)."""
    if len(frame) < TLM_LEN:
        return None
    if frame[0] != TLM_SYNC[0] or frame[1] != TLM_SYNC[1]:
        return None
    if crc16(frame[:14]) != struct.unpack(">H", frame[14:16])[0]:
        return None
    steer_cdeg, enc_delta, pwm_actual = struct.unpack(">hhh", frame[4:10])
    vbat_cv, current_ma = struct.unpack(">HH", frame[10:14])
    status = frame[3]
    return {
        "moduleId": frame[2],
        "id": MODULE_NAMES.get(frame[2], "M%d" % frame[2]),
        "status": status,
        "enabled": bool(status & STATUS_ENABLED),
        "homed": bool(status & STATUS_HOMED),
        "fault": bool(status & STATUS_FAULT),
        "steerDeg": steer_cdeg / 100.0,
        "encDelta": enc_delta,
        "pwm": pwm_actual,
        "volts": vbat_cv / 100.0,
        "amps": current_ma / 1000.0,
    }


def pick_telemetry(buf):
    """Ищет в буфере корректный кадр. → (кадр | None, остаток буфера)."""
    while len(buf) >= TLM_LEN:
        start = buf.find(bytes(TLM_SYNC))
        if start < 0:
            return None, buf[-1:]          # синхробайтов нет — держим хвост
        if start:
            buf = buf[start:]
        if len(buf) < TLM_LEN:
            return None, buf
        frame = buf[:TLM_LEN]
        parsed = parse_telemetry(frame)
        if parsed:
            return parsed, buf[TLM_LEN:]
        buf = buf[1:]                      # CRC не сошёлся — сдвигаемся на байт
    return None, buf


# ============================================================================
# 2. Модель АКБ 12S3P
# ============================================================================
def _interp(table, x, col):
    key, val = (0, 1) if col == 0 else (1, 0)
    if x <= table[0][key]:
        return table[0][val]
    if x >= table[-1][key]:
        return table[-1][val]
    for i in range(1, len(table)):
        a, b = table[i - 1], table[i]
        if x <= b[key]:
            k = (x - a[key]) / (b[key] - a[key] or 1)
            return a[val] + k * (b[val] - a[val])
    return table[-1][val]


def soc_from_voltage(pack_v):
    """SOC, % — по кривой OCV на элемент."""
    return max(0.0, min(100.0, _interp(PACK["ocv"], (pack_v or 0) / PACK["series"], 0)))


def voltage_from_soc(soc):
    return _interp(PACK["ocv"], max(0.0, min(100.0, soc)), 1) * PACK["series"]


def pack_state(pack_v, pack_a, soc=None, temp_c=28.0):
    """Сводка по АКБ для экрана: %, напряжение, ток, запас хода, состояние."""
    soc = soc_from_voltage(pack_v) if soc is None else max(0.0, min(100.0, soc))
    remaining_wh = PACK["capacityWh"] * soc / 100.0
    wh_per_km = PACK["capacityWh"] / 22.0          # паспортные ~22 км на полный заряд
    if pack_v >= PACK["lowV"]:
        level = "НОРМА"
    elif pack_v >= PACK["criticalV"]:
        level = "НИЗКИЙ"
    else:
        level = "КРИТИЧЕСКИЙ"
    return {
        "soc": round(soc, 1),
        "volts": round(pack_v, 2),
        "amps": round(abs(pack_a), 2),
        "watts": round(pack_v * abs(pack_a), 1),
        "remainingWh": round(remaining_wh, 1),
        "rangeKm": round(remaining_wh / wh_per_km, 1),
        "state": "заряд" if pack_a < -0.2 else ("разряд" if pack_a > 0.2 else "покой"),
        "level": level,
        "tempC": round(temp_c, 1),
        "cellMin": round(pack_v / PACK["series"] - 0.011, 3),
        "cellMax": round(pack_v / PACK["series"] + 0.013, 3),
        "thresholds": {"lowV": PACK["lowV"], "criticalV": PACK["criticalV"]},
    }


# ============================================================================
# 3. Источники данных
# ============================================================================
class NoSource:
    """Робот не подключён: ни одного выдуманного значения, все поля пустые (null)."""

    name = "none"

    def read(self):
        motors = [{"id": mid, "title": MODULE_TITLES[mid], "angle": None, "rpm": None,
                   "temp": None, "homed": None, "online": False, "fault": None, "pot": None}
                  for mid in MODULE_NAMES.values()]
        battery = {"soc": None, "volts": None, "amps": None, "watts": None,
                   "remainingWh": None, "rangeKm": None, "state": None, "level": None,
                   "tempC": None, "cellMin": None, "cellMax": None,
                   "thresholds": {"lowV": PACK["lowV"], "criticalV": PACK["criticalV"]}}
        return {"motors": motors, "battery": battery, "cargo": {},
                "mode": None, "route": None, "speedMps": None, "powerKw": None,
                "drive": {"available": False, "canDrive": False, "reason": "source_unavailable",
                          "maxPercent": MAX_DRIVE_PERCENT, "commandedPercent": 0,
                          "commandedModules": {}, "individual": False, "perModule": {},
                          "active": False, "reportedPercent": {}},
                "linkOk": False}


TLM_PREFIX = "@TLM "


#: Откуда у модуля ноль (поле home= прошивки v2): датчик D18, вручную или нет.
HOME_SOURCES = ("opto", "manual", "none")
#: Коды ошибок калибровки прошивки (поле err=) → текст для экрана и журнала.
CALIB_ERRORS = {
    1: "датчик не найден в ±135° от старта",
    2: "датчик не освобождается (залип или флажок шире 30°)",
    3: "кромка не найдена при медленном подходе",
    4: "калибровка прервана командой стоп",
    5: "калибровка не уложилась по времени",
    6: "кромки расходятся между подходами",
}


def _valid_telemetry_crc(payload, checksum):
    if not re.fullmatch(r"[0-9A-F]{4}", checksum):
        return False
    try:
        return crc16(payload.encode("ascii")) == int(checksum, 16)
    except UnicodeEncodeError:
        return False


def _sensor_angle(raw_centidegrees, firmware, ready, calibrating):
    """Угол с датчика обратной связи (энкодер) из того же проверенного кадра.

    Пропущенные/битые значения не превращаются в «измеренный угол» и не должны
    ронять валидный кадр телеметрии.
    """
    if (firmware is None or firmware < ENC_ANGLE_FIRMWARE or not ready or calibrating
            or not isinstance(raw_centidegrees, int)
            or not -18000 <= raw_centidegrees <= 18000):
        return None
    return raw_centidegrees / 100.0


def parse_fast_wheel_line(line, module=None):
    """Проверенный полный кадр; fw22+ несёт роль колеса внутри CRC."""
    if len(line) > 160 or not line.startswith("@F "):
        return None
    payload, sep, checksum = line.rpartition(" ")
    if not sep or not _valid_telemetry_crc(payload, checksum):
        return None
    parts = payload.split(" ")
    if len(parts) not in (19, 20, 21) or parts[0] != "@F" or any(
            not re.fullmatch(r"-?[0-9]+", part) for part in parts[1:]):
        return None
    try:
        values = list(map(int, parts[1:]))
        firmware = values[0]
        # fw26 (и новее fw30) несут доп. поле с углом датчика в сотых градуса.
        if (firmware >= ENC_ANGLE_FIRMWARE) != (len(parts) == 21):
            return None
        enc_c = values.pop() if len(parts) == 21 else None
        if len(parts) >= 20:
            role = {1: "FL", 2: "FR", 3: "RL", 4: "RR"}.get(values.pop(1))
            if firmware < 22 or role is None or (module is not None and module != role):
                return None
            module = role
        elif firmware != 21 or module not in MODULE_TITLES:
            return None
        (firmware, deg, tgt, status, drive, drive_max, servo, rpm10, hz, ppr,
         edges, recent, brake, neutral, neutral_lock, live_id, live_seq, uptime) = values
    except (ValueError, IndexError):
        return None
    # 0x2000 = enc-mode поддерживается (аналог старого STATUS_POT_MODE_SUPPORTED).
    # В fw30 семантика битов сохранена: 0x80 enc откалиброван, 0x1000 enc активен,
    # 0x8000 enc_hold активен.
    if not (21 <= firmware <= 255 and -(2**31) <= deg < 2**31 and -(2**31) <= tgt < 2**31
            and 0 <= status <= 0xFFFF and status & 0x40 and status & 0x2000
            and 1 <= drive_max <= 100 and -drive_max <= drive <= drive_max
            and 0 <= servo <= 180 and 0 <= rpm10 <= 0xFFFFFFFF and 0 <= hz <= 0xFFFF
            and 1 <= ppr <= TACH_PPR_MAX and 0 <= edges <= 0xFFFFFFFF and recent in (0, 1)
            and 0 <= brake <= 0x7FFFFFFF and 0 <= neutral < 0x7FFFFFFF
            and neutral_lock in (0, 1) and 0 <= live_id < 0x7FFFFFFF
            and 0 <= live_seq < 0x7FFFFFFF and 0 <= uptime <= 0xFFFFFFFF):
        return None
    zeroed = bool(status & 0x02)
    enc_ready = bool(status & 0x80)
    enc_on = bool(status & 0x1000)
    enc_h = bool(status & STATUS_ENC_HOLD) if firmware >= ENC_HOLD_FIRMWARE else None
    home = "opto" if zeroed and status & 0x20 else ("manual" if zeroed else "none")
    return {
        "mod": module, "deg": deg / 100.0, "tgt": tgt / 100.0,
        "moving": bool(status & 0x01), "cal": zeroed, "home": home,
        "manualZero": zeroed and home == "manual", "rpm": None, "drivePercent": drive,
        "cycle": bool(status & 0x10), "calib": bool(status & 0x04), "opto": bool(status & 0x08),
        "calibError": (status >> 8) & 0x0F, "firmware": firmware,
        "fullZeroFault": bool(status & 0x4000) if firmware >= 23 else None,
        # Новые имена полей (энкодер вместо потенциометра (совместимость)):
        "enc": enc_ready, "encMode": enc_on,
        "encAngle": _sensor_angle(enc_c, firmware,
                                  zeroed and enc_ready and enc_on
                                  and not bool(status & 0x4000),
                                  bool(status & 0x04)),
        "encHold": enc_h,
        # Синонимы для UI, ещё не переведённого на enc*:
        "pot": enc_ready, "potMode": enc_on,
        "potAngle": _sensor_angle(enc_c, firmware,
                                  zeroed and enc_ready and enc_on
                                  and not bool(status & 0x4000),
                                  bool(status & 0x04)),
        "potHold": enc_h,
        "tach": False,
        "driveMaxPercent": drive_max, "driveDutyPermille": servo * 1000 // 180,
        "driveServoValue": servo, "tachPpr": None, "tachHz": None,
        "scRpm": rpm10 / 10.0, "scHz": hz if hz <= TACH_HZ_MAX else None, "scPpr": ppr,
        "scCount": edges, "scRecent": bool(recent), "uptimeMs": uptime, "brakeId": brake,
        "neutralId": neutral, "neutralLocked": bool(neutral_lock), "liveId": live_id, "liveSeq": live_seq,
    }


def parse_full_zero_reply(line):
    """One checked fw23 response; never merge it with a safety snapshot."""
    text = (line or "").strip()
    if not text.startswith("@Z ") or len(text) > 96:
        return None
    payload, sep, checksum = text.rpartition(" ")
    if not sep or not re.fullmatch(r"[0-9A-Fa-f]{4}", checksum):
        return None
    try:
        if crc16(payload.encode("ascii")) != int(checksum, 16):
            return None
        parts = payload.split()
        if len(parts) != 7 or parts[0] != "@Z" or any(not re.fullmatch(r"-?[0-9]+", p) for p in parts[1:]):
            return None
        fw, role, req, status, stored, proposed = map(int, parts[1:])
    except (UnicodeError, ValueError):
        return None
    if (not 23 <= fw <= 255 or role not in MODULE_NAMES or not 0 < req < 0x7FFFFFFF or
            status not in range(1, 7) or not -2667 <= stored <= 2667 or
            not -(2**31) <= proposed < 2**31):
        return None
    return {"module": MODULE_NAMES[role], "firmware": fw, "id": req,
            "status": status, "storedSteps": stored, "proposedSteps": proposed}


def parse_master_line(line, module=None):
    """Строка монитора мастера "@TLM mod=FL deg=-9.25 moving=1 ..." → dict.

    Остальные строки монитора (текст для человека) возвращают None.
    """
    line = (line or "").strip()
    if line.startswith("@F "):
        return parse_fast_wheel_line(line, module)
    if not line.startswith(TLM_PREFIX):
        return None
    fields = {}
    duplicates = set()
    for token in line[len(TLM_PREFIX):].split():
        key, sep, value = token.partition("=")
        if sep:
            if key in fields:
                duplicates.add(key)
            fields[key] = value
    try:
        angle = float(fields["deg"])
        target = float(fields.get("tgt", "0"))
        firmware = int(fields["fw"]) if "fw" in fields else None
        # v21+ full frames are checked; an old unprotected frame never
        # identifies a port in automatic mode (enforced by the link worker).
        if (firmware is not None and firmware >= 21) or "crc" in fields:
            payload, sep, checksum = line.rpartition(" crc=")
            if not sep or " crc=" in payload or not _valid_telemetry_crc(payload, checksum):
                return None
        if firmware is not None and firmware >= 22:
            role = fields.get("mod", "")
            if duplicates or role not in MODULE_TITLES or (module is not None and module != role):
                return None
            module = role
        else:
            module = module or fields["mod"].upper()
        separate_sc = firmware is not None and firmware >= SC_SEPARATE_FIELDS_FIRMWARE
        # SC v16+ не подменяет исторические rpm/tach. Одометрия v17 явно
        # использует scCount/scPpr, поэтому старые потребители не активируются.
        rpm = None if separate_sc else (float(fields["rpm"]) if "rpm" in fields else None)
        drive_percent = int(fields["drive"]) if "drive" in fields else None
        calib_error = int(fields["err"]) if "err" in fields else None
        home = fields.get("home")
        # Старый tach отключён; показания SC приходят по отдельным sc_*.
        tach = (False if separate_sc else
                ({"0": False, "1": True}.get(fields.get("tach")) if "tach" in fields else None))
        try:
            drive_max = int(fields["dmax"]) if "dmax" in fields else None
            drive_duty = int(fields["duty"]) if "duty" in fields else None
            drive_servo = int(fields["sv"]) if "sv" in fields else None
            tach_ppr = int(fields["ppr"]) if "ppr" in fields else None
            tach_hz = int(fields["hz"]) if "hz" in fields else None
        except ValueError:
            return None
        # Неисправная диагностическая величина не должна обрывать основной
        # кадр и тем самым выключать тягу по таймауту телеметрии.
        def display_field(key, convert, valid):
            try:
                value = convert(fields[key])
                return value if valid(value) else None
            except (KeyError, ValueError, OverflowError):
                return None

        # fw30 (двойной модуль, энкодер вместо потенциометра (совместимость)) шлёт enc/em/eh/en;
        # старые fw22-29 шлют pot/pm/ph/pa. Нормализуем в единые переменные.
        is_enc_fw = (firmware is not None and firmware >= 30)
        sens_ready_key = "enc" if is_enc_fw else "pot"
        sens_mode_key = "em" if is_enc_fw else "pm"
        sens_hold_key = "eh" if is_enc_fw else "ph"
        sens_angle_key = "en" if is_enc_fw else "pa"
        sens_angle_c = display_field(sens_angle_key, int, lambda value: -18000 <= value <= 18000)
        sc_rpm = display_field("sc_rpm", float, lambda value: math.isfinite(value) and value >= 0)
        sc_hz = display_field("sc_hz", int, lambda value: 0 <= value <= TACH_HZ_MAX)
        sc_ppr = display_field("sc_ppr", int, lambda value: 1 <= value <= TACH_PPR_MAX)
        sc_count = (display_field("sc_count", int, lambda value: 0 <= value <= 0xFFFFFFFF)
                    if firmware is not None and firmware >= 17 else None)
        sc_recent = (display_field("sc_recent", int, lambda value: value in (0, 1))
                     if firmware is not None and firmware >= 19 else None)
        uptime_ms = (display_field("t", int, lambda value: 0 <= value <= 0xFFFFFFFF)
                     if firmware is not None and firmware >= 17 else None)
        brake_id = (display_field("brake_id", int, lambda value: 0 <= value <= 0x7FFFFFFF)
                    if firmware is not None and firmware >= 17 else None)
        neutral_id = (display_field("neutral_id", int, lambda value: 0 <= value <= 0x7FFFFFFE)
                      if firmware is not None and firmware >= 18 else None)
        neutral_lock = (display_field("neutral_lock", int, lambda value: value in (0, 1))
                        if firmware is not None and firmware >= 18 else None)
        live_id = (display_field("live_id", int, lambda value: 0 <= value < 0x7FFFFFFF)
                   if firmware is not None and firmware >= 20 else None)
        live_seq = (display_field("live_seq", int, lambda value: 0 <= value < 0x7FFFFFFF)
                    if firmware is not None and firmware >= 20 else None)
        if firmware is not None and firmware >= 22:
            bool_keys = {"moving", "cal", "cycle", "calib", "opto", "tach",
                         sens_ready_key, sens_mode_key}
            required = {"mod", "deg", "tgt", "moving", "cal", "cycle", "calib", "opto", "home",
                        "err", "drive", "fw", sens_ready_key, sens_mode_key, "tach", "dmax", "sv", "duty", "sc_rpm",
                        "sc_hz", "sc_ppr", "sc_count", "sc_recent", "brake_id", "neutral_id",
                        "neutral_lock", "live_id", "live_seq", "t", "crc"}
            if firmware >= ENC_HOLD_FIRMWARE:
                required.add(sens_hold_key)
                bool_keys.add(sens_hold_key)
            if (not required.issubset(fields) or any(fields[k] not in {"0", "1"}
                    for k in bool_keys)
                    or drive_percent is None
                    or calib_error is None or drive_max is None or drive_servo is None
                    or sc_rpm is None or sc_ppr is None or sc_count is None or sc_recent is None
                    or uptime_ms is None or brake_id is None or neutral_id is None or neutral_lock is None
                    or live_id is None or live_seq is None):
                return None
        if firmware is not None and firmware >= 23 and fields.get("zfault") not in {"0", "1"}:
            return None
        if firmware is not None and firmware >= ENC_HOLD_FIRMWARE and fields.get(sens_hold_key) not in {"0", "1", None}:
            return None
        for key, value in (("tach", tach),):
            if key in fields and value is None:
                return None
        drive_ceiling = drive_max if drive_max is not None else MAX_DRIVE_PERCENT
        if (module not in MODULE_TITLES or not math.isfinite(angle) or
                not math.isfinite(target) or (rpm is not None and (not math.isfinite(rpm) or rpm < 0)) or
                (drive_percent is not None and abs(drive_percent) > drive_ceiling) or
                (calib_error is not None and not 0 <= calib_error <= 15) or
                (home is not None and home not in HOME_SOURCES) or
                (drive_max is not None and not 1 <= drive_max <= 100) or
                (drive_duty is not None and
                 not DRIVE_DUTY_MIN_PERMILLE <= drive_duty <= DRIVE_DUTY_MAX_PERMILLE) or
                (drive_servo is not None and not 0 <= drive_servo <= 180) or
                (tach_ppr is not None and not 1 <= tach_ppr <= TACH_PPR_MAX) or
                (tach_hz is not None and not 0 <= tach_hz <= TACH_HZ_MAX)):
            return None
        zeroed = fields.get("cal") == "1"
        if home is None:
            home = "manual" if zeroed else "none"
        sens_ready = fields.get(sens_ready_key) == "1"
        sens_mode_on = fields.get(sens_mode_key) == "1" if fields.get(sens_mode_key) in {"0", "1"} else False
        sens_hold_on = (fields.get(sens_hold_key) == "1") if (firmware is not None and
                       firmware >= ENC_HOLD_FIRMWARE and fields.get(sens_hold_key) in {"0", "1"}) else None
        full_zero_ok = fields.get("zfault") == "0"
        enc_angle_val = _sensor_angle(sens_angle_c, firmware,
                                      sens_ready and zeroed and sens_mode_on and full_zero_ok,
                                      fields.get("calib") == "1")
        return {
            "mod": module,
            "deg": angle,
            "tgt": target,
            "moving": fields.get("moving") == "1",
            "cal": zeroed,
            "home": home if zeroed else "none",
            "manualZero": zeroed and home == "manual",
            "rpm": rpm,
            "drivePercent": drive_percent,
            "cycle": fields.get("cycle") == "1",
            "calib": fields.get("calib") == "1",
            "opto": fields.get("opto") == "1",
            "calibError": calib_error,
            "firmware": firmware,
            "fullZeroFault": (fields["zfault"] == "1") if firmware is not None and firmware >= 23 else None,
            # Новые имена (энкодер)
            "enc": sens_ready,
            "encMode": sens_mode_on if fields.get(sens_mode_key) in {"0", "1"} else None,
            "encAngle": enc_angle_val,
            "encHold": sens_hold_on,
            # Синонимы (чтобы не сломать UI до его перевода)
            "pot": sens_ready,
            "potMode": sens_mode_on if fields.get(sens_mode_key) in {"0", "1"} else None,
            "potAngle": enc_angle_val,
            "potHold": sens_hold_on,
            "tach": tach,
            "driveMaxPercent": drive_max,
            "driveDutyPermille": drive_duty,
            "driveServoValue": drive_servo,
            "tachPpr": tach_ppr,
            "tachHz": tach_hz,
            "scRpm": sc_rpm,
            "scHz": sc_hz,
            "scPpr": sc_ppr,
            "scCount": sc_count,
            "scRecent": bool(sc_recent) if sc_recent is not None else None,
            "uptimeMs": uptime_ms,
            "brakeId": brake_id,
            "neutralId": neutral_id,
            "neutralLocked": bool(neutral_lock) if neutral_lock is not None else None,
            "liveId": live_id,
            "liveSeq": live_seq,
        }
    except (KeyError, ValueError):
        return None


def _load_maneuvers():
    """Ядро манёвров (``robot_control/maneuvers.py``) — по возможности.

    ``backend.py`` можно запустить и как отдельный скрипт из ``slam_gui``, где
    корень репозитория не в ``sys.path``. Тогда манёвры просто недоступны
    (``maneuver.supported = False``), а не роняют весь сервер при импорте.
    """
    try:
        from robot_control import maneuvers as core
    except Exception:                     # noqa: BLE001 — без ядра живём дальше
        return None
    return core


class _ExpiringCommand(bytes):
    """A queued real-time command must not be written after its deadline."""
    def __new__(cls, payload, deadline):
        command = super().__new__(cls, payload)
        command.deadline = deadline
        return command


class _WakeQueue(queue.Queue):
    """Wake the dispatcher when work arrives, instead of polling for commands."""

    def __init__(self, event, maxsize=0):
        super().__init__(maxsize=maxsize)
        self._event = event

    def put(self, item, block=True, timeout=None):
        super().put(item, block=block, timeout=timeout)
        self._event.set()


class _WheelLink:
    """Открытый USB-порт колеса: очередь команд и набор опознанных на нём модулей.

    С новой двухканальной прошивкой fw30 один порт может обслуживать два колеса
    (например FL+FR на переднем модуле), поэтому self.module оставлен для
    обратной совместимости (первое опознанное колесо), а основной набор —
    self.modules.
    """

    def __init__(self, path):
        self.path = path
        self.device = os.path.realpath(path)
        self.fingerprint = None
        self.rx = bytearray()
        self.rx_discard = False
        self.module = None               # первое опознанное колесо (совместимость)
        self.modules = set()             # все колёса на этом порту
        self.dual_firmware = False       # признак двухканальной прошивки fw30+
        self.paired_commands = False      # fw34+: CRC-protected two-channel packets
        #: Уже отправляли «e1» (включить прерывания KY-040) на этом порту.
        self.encoders_attached = False
        self.legacy_wheel = False        # wheel protocol without a checked role
        self.commands = queue.Queue(maxsize=16)
        # One dedicated writer waits on this queue while the reader blocks on
        # telemetry. Disconnecting the reader stops the writer before reopening.
        self.writer_stop = threading.Event()
        self.writer_error = None
        #: Открытый pyserial-порт. Нужен, чтобы освободить USB перед
        #: прошивкой платы (avrdude не может работать с занятым портом).
        self.serial = None


#: Порт не занимался межпроцессным замком: callback не передан (отдельный
#: запуск без пульта) — ведём себя как раньше, без замков.
_UNCLAIMED = object()


class MasterSource:
    """Четыре колеса на USB-модулях (2 двухканальных платы); автоматический режим принимает только fw22+ с проверенной ролью.

    Discovery is passive: no commands are sent to an unidentified device.
    Duplicate or changed identities latch a fault and stop all known wheels.
    ``module_ports`` remains an explicit low-level legacy/test interface; the
    onboard application uses automatic mode, never the old assignments.
    """

    name = "master"
    supports_individual_steer = True
    supports_drive = True
    #: Каждое колесо — своё USB и своя плата, поэтому тягу можно давать одному
    #: колесу («t FL 8»), не трогая остальные: так делают разворот на месте и
    #: проверку одного мотора.
    supports_individual_drive = True
    supports_calibration = True
    #: Манёвры тяги: настоящий раннер создаётся в ``__init__``; у «пустого»
    #: источника (тесты, режим без шасси) их просто нет.
    maneuvers = None
    maneuver_core = None
    _maneuver_context = threading.local()
    STALE_S = 1.0
    DRIVE_STALE_S = 0.75
    MAX_STEER_DEG = STEER_LIMIT_DEG
    MAX_DRIVE_PERCENT = MAX_DRIVE_PERCENT
    MESSAGE_LIMIT = 40
    #: Сколько ждать строку @TLM после открытия порта (плата перезагружается).
    PROBE_S = 5.0
    #: Пауза перед повторным открытием порта, с которого ничего не пришло.
    RETRY_S = 2.0
    # Recover a wedged USB stream, not an ordinary missed 250 ms frame.
    TELEMETRY_TIMEOUT_S = 10.0
    MAX_LINE_BYTES = 1024
    #: Как часто менеджер пересматривает список портов-кандидатов.
    RESCAN_S = 2.0
    AUTO_RESCAN_S = 0.25  # promptly notice newly attached/replaced USB devices
    #: Как часто обновляем отметку «здесь колесо» (её срок жизни — 60 с).
    TAG_REFRESH_S = 15.0

    def __init__(self, port=None, baud=115200, on_message=None, on_status=None,
                 port_provider=None, probe=None, claim=None, release=None,
                 yield_to_lidar=None, tag_module=None, untag_module=None,
                 module_ports=None, auto_discovery=False, blocked_ports=None,
                 publish_discovery=None, passive_lidar_probe=None,
                 manual_ports=False):
        self.passive_lidar_probe = passive_lidar_probe if auto_discovery else None
        self.auto_discovery = bool(auto_discovery)
        #: True — список портов задал оператор (RC_WHEEL_PORTS). Сканирования
        #: USB нет: открываются только эти порты, роли доказывает телеметрия.
        self.manual_ports = bool(manual_ports)
        self.port_provider = port_provider if self.auto_discovery else None
        self.blocked_ports = blocked_ports if self.auto_discovery else None
        self.publish_discovery = publish_discovery if self.auto_discovery else None
        self._publish_lock = threading.Lock()
        # Manual routing is retained only for callers explicitly opting out of
        # auto discovery; production never mixes an unverified mapping with it.
        if self.auto_discovery and module_ports:
            raise ValueError("Автопоиск нельзя совмещать с ручным назначением колёс")
        self.module_ports = {}
        seen = set()
        for module, path in (module_ports or {}).items():
            if not path:
                continue
            if module not in MODULE_TITLES:
                raise ValueError("Неизвестное колесо: %s" % module)
            real = os.path.realpath(path)
            if real in seen:
                raise ValueError("Один USB-порт нельзя назначить двум колёсам")
            seen.add(real)
            self.module_ports[module] = path
        ports = list(self.module_ports.values())
        self.configured_port = ports[0] if ports else None
        self.port = None                 # первый опознанный порт (для экрана)
        self.ports = ports
        self.candidates = [p for p in ports if os.path.exists(p)]
        self.excluded_candidates = []    # present devices skipped by operator/active-owner exclusions
        self.baud = baud
        self.lock = threading.Lock()
        self.frames = {}                 # модуль → (последний кадр, время)
        self.modules = {}                # модуль → порт (кто где опознан)
        self.links = {}                  # порт → _WheelLink открытого порта
        self.drive_percent = 0
        #: Тяга отдельных колёс: модуль → последний отправленный процент.
        #: Пусто, пока едет «вся телега» общей командой t N.
        self.drive_modules = {}
        self.drive_last_command = 0.0
        # Значения прямой команды и время последнего heartbeat (монотонные часы).
        self.servo_commands = {}
        # Останов и раздача очереди не должны обгонять друг друга.
        self._commands_lock = threading.RLock()
        # Неизвестное состояние тормоза запрещает отправку всех команд движения до
        # подтверждённого возврата тормоза на всех модулях.
        self._neutral_inhibit = False
        # A durable pending marker prevents driving after an interrupted
        # multi-board EEPROM commit, even across an onboard-server restart.
        from robot_control.full_zero import pending_path
        self._full_zero_pending_path = pending_path()
        self._full_zero_inhibit = self._full_zero_pending_path.exists()
        self._full_zero_pending = self._full_zero_inhibit
        # Once observed, a memory fault survives cancellation/replacement in
        # this process until все модули подтвердили a new full zero.
        self._full_zero_fault_latched = False
        # Fault detection and operator actions can mark the journal on
        # different threads; serialize those writes with final removal.
        self._full_zero_journal_lock = threading.RLock()
        self._full_zero_fault_epoch = 0
        self._full_zero_recovered_epoch = 0
        self._full_zero_context = threading.local()
        self._full_zero_acks = {}
        self._full_zero_request_id = 0
        # Random starting point avoids treating telemetry from a previous
        # server process as acknowledgement of its first STOP.
        self._brake_id = secrets.randbelow(0x7FFFFFFE) + 1
        #: Манёвры тяги («метр вперёд», «90° на месте»). Раннер тикает в потоке
        #: порта, сам держит heartbeat и сам гасит тягу на цели; его настройки
        #: (метры, градусы, процент, геометрия шасси) лежат в data/maneuvers.json.
        self.maneuver_core = _load_maneuvers()
        # Сам манёвр не отменяет себя, но ручная команда из другого потока
        # обязана дождаться текущего тика и остановить его.
        self._maneuver_context = threading.local()
        self._manual_motion_lock = threading.RLock()
        self.maneuvers = (self.maneuver_core.ManeuverRunner(
            self.maneuver_core.load_config(), brake=self._brake_all)
            if self.maneuver_core is not None else None)
        self._dispatch_wakeup = threading.Event()
        self.commands = _WakeQueue(self._dispatch_wakeup, maxsize=16)
        self.serial_ready = threading.Event()
        self.messages = []               # строки «# FL: …» прошивки: (время, текст)
        self.on_message = on_message     # их же — в журнал экрана
        self.on_status = on_status       # «порт не найден / колёса на связи»
        #: Межпроцессный замок порта (см. docstring класса): ``claim(port)`` →
        #: владение или ``None`` (порт занят лидаром/вторым процессом),
        #: ``release(владение)`` — снять.
        self.claim = claim
        self.release = release
        #: ``yield_to_lidar(port)`` → True, пока порт нужен лидару.
        self.yield_to_lidar = yield_to_lidar
        #: Отметка «на этом порту подтвердилось колесо» (её видит лидар).
        self.tag_module = tag_module
        self.untag_module = untag_module
        self.last_error = ""
        self._last_status = None
        self._stop = False
        self._serial = None
        self._spawning = set()
        self._cooldown = {}              # порт → время следующей попытки открыть
        self._unknown_devices = {}       # real path → fingerprint after passive probe
        self._unknown_checked_at = {}     # real path → monotonic check time
        self._bms_results = {}           # real path → (fingerprint, BMS=True / lidar=False)
        self._manual_lidar_probes = set()  # one-shot, operator-confirmed LDS start
        self.identity_fault = ""         # latched until restart after a conflict
        self._duplicate_links = set()    # порты, объявившие чужую роль колеса
        self._discovery_stops = 0       # prevent re-enabling while STOP is being queued
        #: Пока True, порты не открываются. Нужно только для ручной прошивки
        #: утилитой (`scripts/flash_firmware.sh`): avrdude не может открыть порт,
        #: который читает программа. Сама программа не прошивает ничего.
        self._hold_ports = False
        threading.Thread(target=self._reader, daemon=True).start()

    def _modules_to_links(self):
        """Словарь имя колеса → ссылка на его порт (учитывает двойные модули fw30+)."""
        out = {}
        links = getattr(self, "links", None) or {}
        for link in links.values():
            mods = link.modules if link.modules else ({link.module} if link.module else set())
            for m in mods:
                out[m] = link
        return out

    def _all_modules_found(self):
        """Все четыре колеса опознаны (неважно, на 2 или 4 портах)."""
        frames = getattr(self, "frames", None) or {}
        return all(m in frames for m in MODULE_TITLES)

    @property
    def ports_held(self):
        """Порты колёс сейчас отпущены под ручную прошивку."""
        return self._hold_ports

    def resume_ports(self):
        """Разрешить открытие портов после прошивки."""
        self._hold_ports = False
        self._cooldown.clear()
        try:
            self._note_status("info", "колёса: прошивка закончена — подключаюсь к платам")
        except Exception:                 # noqa: BLE001 — журнал не критичен
            pass

    def suspend_ports(self, wait_s=2.0):
        """Освободить USB-порты под прошивку: закрыть их и не открывать заново.

        Прошивка (avrdude/arduino-cli), запущенная вручную, не может открыть порт,
        который читает программа, поэтому на её время порты отпускаются, а после —
        снова подключаются (``resume_ports``). Движение к этому моменту уже
        остановлено: тягу снимает вызывающий.
        """
        import time as _time

        self._hold_ports = True
        with self.lock:
            links = list(self.links.values())
        for link in links:
            device = getattr(link, "serial", None)
            if device is None:
                continue
            try:
                device.close()
            except Exception:             # noqa: BLE001 — порт уже закрыт
                pass
        deadline = _time.monotonic() + max(0.0, float(wait_s))
        while _time.monotonic() < deadline:
            with self.lock:
                if not self.links:
                    break
            _time.sleep(0.05)
        try:
            self._note_status("info", "колёса: порты освобождены под прошивку плат")
        except Exception:                 # noqa: BLE001
            pass
        return True                       # порты на паузе до resume_ports()

    @staticmethod
    def _port_error_hint(exc):
        """Понятная причина ошибки pyserial — прямо в журнал экрана."""
        low = str(exc or "").lower()
        if "permission" in low or "access is denied" in low:
            return " — нет прав: sudo usermod -aG dialout $USER, затем войдите заново"
        if ("exclusively lock" in low or "resource temporarily unavailable" in low
                or "busy" in low):
            return " — порт занят другой программой (монитор порта или второй процесс)"
        return ""

    def _note_status(self, level, text):
        """Сообщить о порте один раз, а не каждые две секунды."""
        text = str(text or "").strip()
        if not text:
            return
        with self.lock:
            if text == self._last_status:
                return
            self._last_status = text
        callback = getattr(self, "on_status", None)
        if callback is not None:
            try:
                callback(level, text)
            except Exception:                 # noqa: BLE001 — журнал не ломает чтение
                pass

    def feed(self, line, now=None, module=None):
        """Принимает строку монитора; True, если это телеметрия.

        Строки «# FL: …» — сообщения прошивки для человека (калибровка, ошибки
        датчика): они сохраняются и уходят в журнал.
        """
        now = time.time() if now is None else now
        frame = parse_master_line(line, module=module)
        if frame is None:
            text = (line or "").strip()
            if text.startswith("# ") and len(text) > 2:
                self._note_message(text[2:], now)
            return False
        with self.lock:
            self.frames[frame["mod"]] = (frame, now)
        return True

    def _note_message(self, text, now):
        messages = getattr(self, "messages", None)
        if messages is None:
            return
        with self.lock:
            messages.append((now, text))
            del messages[:-self.MESSAGE_LIMIT]
        callback = getattr(self, "on_message", None)
        if callback is not None:
            try:
                callback(text)
            except Exception:                 # noqa: BLE001 — журнал не ломает чтение порта
                pass

    def recent_messages(self, limit=10):
        with self.lock:
            items = list(getattr(self, "messages", None) or [])[-limit:]
        return [{"ts": round(ts, 3), "text": text} for ts, text in items]

    # --------------------------------------------------------------- команды #
    @staticmethod
    def _command_module(command):
        """Какому колесу адресована команда: «w FL 12.5» или «t FL 8» → ``FL``.

        Адресные команды (w/t/u/j/zq) несут имя колеса вторым токеном.
        Широковещательные (b/z/n/s q/k/p/?/e0/e1) уходят всем портам.
        На двойной прошивке fw30+ имя остаётся в кадре при отправке
        (прошивка разбирает его сама); на старых одноканальных прошивках
        имя снимается в :meth:`_command_for_link`.
        """
        try:
            text = bytes(command).decode("ascii", "ignore").strip()
        except Exception:                     # noqa: BLE001 — битые байты не команда
            return None
        parts = text.split()
        if len(parts) >= 2 and parts[0].lower() in ("w", "t", "u", "j", "zq", "zc", "q", "v", "b", "m"):
            token = parts[1].upper()
            if token in MODULE_TITLES:
                return token
        return None

    def observed_neutral(self):
        """Даже после перезапуска сервера не управлять платой на нейтрали."""
        with self.lock:
            return any(entry and (entry[0].get("firmware") or 0) >= 18 and
                       (entry[0].get("neutralId") != 0 or entry[0].get("neutralLocked") is not False)
                       for entry in (getattr(self, "frames", None) or {}).values())

    def _full_zero_memory_fault(self):
        # Called with or without the command gate; preserve gate → state lock order.
        with self.lock:
            return any(entry and entry[0].get("fullZeroFault") is True
                       for entry in (getattr(self, "frames", None) or {}).values())

    def _neutral_blocks_motion(self):
        context = getattr(self, "_full_zero_context", None)
        wizard = bool(getattr(self, "_full_zero_inhibit", False) and
                      not getattr(context, "allowed", False))
        return bool(wizard or getattr(self, "_neutral_inhibit", False) or self.observed_neutral())

    @contextmanager
    def _full_zero_allowed(self):
        context = self._full_zero_context
        previous = getattr(context, "allowed", False)
        context.allowed = True
        try:
            yield
        finally:
            context.allowed = previous

    def begin_full_zero(self):
        """Reserve every motion path before issuing a fresh tagged STOP."""
        with getattr(self, "_manual_motion_lock", nullcontext()):
            with self._commands_lock:
                if getattr(self, "_neutral_inhibit", False) or self.observed_neutral():
                    return {"ok": False, "reason": "neutral_locked"}
                if not self.serial_ready.is_set():
                    return {"ok": False, "reason": "serial_unavailable"}
                with self.lock:
                    dual = any((entry[0].get("firmware") or 0) >= 30
                               for entry in self.frames.values() if entry)
                if dual:
                    # fw30–35 do not implement durable zq/zc EEPROM semantics.
                    return {"ok": False, "reason": "full_zero_not_supported"}
                if getattr(self, "_full_zero_session", False):
                    return {"ok": False, "reason": "full_zero_active"}
                self._full_zero_session = True
                self._full_zero_inhibit = True
            # Do not hold the command gate across the runner's cancellation.
            # Once reserved, a failed STOP is *not* permission to move: keep
            # the interlock until a fresh brake from all four is confirmed.
            try:
                self._cancel_maneuver("full_zero")
                result = self.brake_for_keyboard()  # s q + tagged b, including steering
            except Exception:  # noqa: BLE001 — retain the fail-closed reservation
                result = {"ok": False, "reason": "brake_unconfirmed"}
            if not result.get("ok"):
                result["reserved"] = True
            return result

    def full_zero_calibrate(self):
        with self._full_zero_allowed():
            return self.calibrate_module("ALL")

    def full_zero_steer(self, module, angle, request_id):
        # Put the move and a tagged idle query in one ordered per-wheel write.
        # A stale target echo alone cannot confirm a repeated 0.1° adjustment.
        # steer_module cancels a maneuver before taking the command gate;
        # holding that gate here would invert the maneuver-tick lock order.
        with self._full_zero_allowed():
            return self.steer_module(module, angle, _full_zero_probe=request_id)

    def full_zero_move_probe(self, module, request_id, angle=None):
        if (module not in MODULE_TITLES or type(request_id) is not int or
                not 0 < request_id < 0x7FFFFFFF or
                (angle is not None and (type(angle) not in (int, float) or
                                        not math.isfinite(angle) or abs(angle) > 20))):
            return {"ok": False, "reason": "payload"}
        with self._commands_lock, self._full_zero_allowed():
            if not getattr(self, "_full_zero_session", False) or not self.serial_ready.is_set():
                return {"ok": False, "reason": "serial_unavailable"}
            if self._neutral_blocks_motion():
                return {"ok": False, "reason": "neutral_locked"}
            if self._full_zero_memory_fault():
                return {"ok": False, "reason": "full_zero_eeprom_fault"}
            now = time.time()
            with self.lock:
                link = self._modules_to_links().get(module)
                entry = self.frames.get(module)
                if link is None or not entry or now - entry[1] >= self.DRIVE_STALE_S:
                    return {"ok": False, "reason": "module_offline"}
                if ((entry[0].get("firmware") or 0) < 23 or
                        type(entry[0].get("fullZeroFault")) is not bool):
                    return {"ok": False, "reason": "firmware_update_required"}
                # Отсылаем адресную команду: w <col> угол / zq <id> → колесо
                # на двойном порту разбирает само, чужое игнорирует.
                wcmd = ("w %s %.1f\n" % (module, angle)) if angle is not None else ""
                command = wcmd + ("zq %s %d\n" % (module, request_id))
                # На одноканальном порту колонка снимается и `zq <id>` получает
                # числовой аргумент — иначе прошивка игнорирует строку.
                wire = b"".join(self._command_for_link(part.encode("ascii"), link)
                                for part in command.splitlines(True))
                try:
                    # Set the ID while the state lock is held, before the
                    # writer can cause an ACK to be parsed by the reader.
                    self._full_zero_request_id = request_id
                    self._full_zero_acks = {}
                    link.commands.put_nowait(wire)
                except queue.Full:
                    return {"ok": False, "reason": "command_queue_full"}
        return {"ok": True, "id": request_id}

    def full_zero_request(self, operation, request_id):
        """Send zq/zc only to four verified live roles, with distinct ACK IDs."""
        if operation not in {"zq", "zc"} or type(request_id) is not int or not 0 < request_id < 0x7FFFFFFF:
            return {"ok": False, "reason": "payload"}
        with self._commands_lock:
            if not getattr(self, "_full_zero_session", False) or not self.serial_ready.is_set():
                return {"ok": False, "reason": "serial_unavailable"}
            if getattr(self, "_neutral_inhibit", False) or self.observed_neutral():
                return {"ok": False, "reason": "neutral_locked"}
            now = time.time()
            with self.lock:
                links = self._modules_to_links()
                frames = dict(self.frames)
            if not self._all_modules_found():
                return {"ok": False, "reason": "module_offline"}
            if any(m not in frames or now - frames[m][1] >= self.DRIVE_STALE_S or
                   (frames[m][0].get("firmware") or 0) < 23 for m in MODULE_TITLES):
                return {"ok": False, "reason": "firmware_update_required"}
            if any(type(frames[m][0].get("fullZeroFault")) is not bool or
                   frames[m][0]["fullZeroFault"] for m in MODULE_TITLES):
                return {"ok": False, "reason": "full_zero_eeprom_fault"}
            if any(links[m].commands.full() for m in MODULE_TITLES):
                return {"ok": False, "reason": "command_queue_full"}
            with self.lock:
                self._full_zero_request_id = request_id
                self._full_zero_acks = {}
            command = ("%s %d\n" % (operation, request_id)).encode("ascii")
            try:
                for module in MODULE_TITLES:
                    links[module].commands.put_nowait(command)
            except queue.Full:
                # It may be a partial commit; the controller retains its journal.
                self._brake_all()
                return {"ok": False, "reason": "command_queue_full"}
        return {"ok": True, "id": request_id}

    def full_zero_acks(self, request_id):
        with self.lock:
            if self._full_zero_request_id != request_id:
                return {}
            return dict(self._full_zero_acks)

    def full_zero_reset_faults(self, modules, brake_id, request_id):
        """Explicit, journalled fw23 service reset, targeted only to faulty wheels.

        zr's existing firmware interlocks still apply. A tagged zq follows it
        in the same FIFO; status 3 verifies a healthy EEPROM and no set zero.
        """
        if (not isinstance(modules, list) or not modules or
                any(not isinstance(module, str) or module not in MODULE_TITLES for module in modules) or
                len(modules) != len(set(modules)) or
                type(brake_id) is not int or brake_id <= 0 or
                type(request_id) is not int or not 0 < request_id < 0x7FFFFFFF):
            return {"ok": False, "reason": "payload"}
        with self._commands_lock:
            if (not getattr(self, "_full_zero_session", False) or
                    not getattr(self, "_full_zero_pending", False) or not self.serial_ready.is_set()):
                return {"ok": False, "reason": "serial_unavailable"}
            if getattr(self, "_neutral_inhibit", False) or self.observed_neutral():
                return {"ok": False, "reason": "neutral_locked"}
            now = time.time()
            with self.lock:
                links = self._modules_to_links()
                frames = dict(self.frames)
            if not self._all_modules_found():
                return {"ok": False, "reason": "module_offline"}
            for module in MODULE_TITLES:
                entry = frames.get(module)
                if not entry or now - entry[1] >= self.DRIVE_STALE_S:
                    return {"ok": False, "reason": "module_offline"}
                frame = entry[0]
                if (type(frame.get("firmware")) is not int or frame["firmware"] < 23 or
                        type(frame.get("fullZeroFault")) is not bool):
                    return {"ok": False, "reason": "firmware_update_required"}
                if (frame.get("brakeId") != brake_id or frame.get("drivePercent") != 0 or
                        frame.get("moving") is not False or frame.get("calib") is not False or
                        frame.get("cycle") is not False or frame.get("neutralLocked") is not False or
                        frame.get("neutralId") != 0 or frame.get("scRecent") is not False or
                        not isinstance(frame.get("scRpm"), (int, float)) or
                        not 0 <= frame["scRpm"] <= 1):
                    return {"ok": False, "reason": "brake_unconfirmed"}
            if any(frames[m][0].get("fullZeroFault") is not True for m in modules):
                return {"ok": False, "reason": "eeprom_reset_unconfirmed"}
            if any(frames[m][0].get("cal") is not False for m in modules):
                return {"ok": False, "reason": "eeprom_reboot_required"}
            if any(links[m].commands.full() for m in modules):
                return {"ok": False, "reason": "command_queue_full"}
            with self.lock:
                self._full_zero_request_id = request_id
                self._full_zero_acks = {}
            command = ("zr CONFIRM\nzq %d\n" % request_id).encode("ascii")
            try:
                for module in modules:
                    links[module].commands.put_nowait(command)
            except queue.Full:
                # Some resets may already be queued: retain the pending latch.
                return {"ok": False, "reason": "command_queue_full"}
        return {"ok": True, "id": request_id}

    def _persist_detected_full_zero_fault(self, epoch):
        # A delayed worker must not recreate a marker after a fully confirmed
        # save has already resolved the fault that scheduled it.
        with self._full_zero_journal_lock:
            if epoch <= self._full_zero_recovered_epoch:
                return
            try:
                result = self.full_zero_mark_pending()
            except Exception:  # noqa: BLE001 — the in-memory inhibit remains
                result = {"ok": False}
        if not result.get("ok"):
            self._note_status("error", "Ошибка памяти полного нуля: журнал не записан; "
                              "блокировка пока только в памяти процесса")

    def full_zero_mark_pending(self):
        from robot_control.full_zero import write_pending
        with self._full_zero_journal_lock:
            try:
                write_pending(self._full_zero_pending_path)
            except OSError:
                # replace() can have succeeded even if directory fsync failed.
                self._full_zero_pending = self._full_zero_pending_path.exists()
                return {"ok": False, "reason": "journal_unavailable"}
            self._full_zero_pending = True
            return {"ok": True}

    def full_zero_clear_pending(self):
        from robot_control.full_zero import clear_pending
        # Called only after four matching commit ACKs. Never hold the command
        # gate during disk I/O: a fresh fault must be able to dispatch STOP.
        # The epoch detects a fault reported while unlink/fsync was in flight.
        with self._full_zero_journal_lock:
            with self._commands_lock:
                if self._full_zero_memory_fault():
                    self._full_zero_fault_latched = True
                    return {"ok": False, "reason": "eeprom_error"}
                epoch = self._full_zero_fault_epoch
            try:
                clear_pending(self._full_zero_pending_path)
            except OSError:
                return {"ok": False, "reason": "journal_unavailable"}
            with self._commands_lock:
                fault_changed = (self._full_zero_fault_epoch != epoch or
                                 self._full_zero_memory_fault())
                if fault_changed:
                    self._full_zero_fault_latched = True
                else:
                    self._full_zero_pending = False
                    self._full_zero_fault_latched = False
                    self._full_zero_recovered_epoch = epoch
            if fault_changed:
                # We may have just unlinked the old marker. Recreate it before
                # releasing the journal lock; the fault handler can STOP in
                # parallel and also has its own retrying persistence worker.
                restored = self.full_zero_mark_pending()
                if not restored.get("ok"):
                    return {"ok": False, "reason": "journal_unavailable"}
                return {"ok": False, "reason": "eeprom_error"}
        return {"ok": True}

    def stop_full_zero(self):
        # Revoke any in-flight wizard context before clearing motion queues.
        with self._commands_lock:
            self._full_zero_session = False
            self._full_zero_inhibit = True
            return self.brake_for_keyboard()

    def finish_full_zero(self):
        with self._commands_lock:
            self._full_zero_session = False
            # Cancelling before recovery must not clear the chassis-wide
            # interlock while a board still reports corrupt EEPROM.
            self._full_zero_inhibit = bool(getattr(self, "_full_zero_pending", False) or
                                           getattr(self, "_full_zero_fault_latched", False) or
                                           self._full_zero_memory_fault())

    def _queue_motion(self, command):
        """Атомарно учитывать блокировку старого состояния и ставить команду в очередь."""
        with getattr(self, "_commands_lock", nullcontext()):
            context = getattr(self, "_full_zero_context", None)
            if getattr(context, "allowed", False) and not getattr(self, "_full_zero_session", False):
                return {"ok": False, "reason": "full_zero_stopped"}
            if getattr(self, "auto_discovery", False) and not self.serial_ready.is_set():
                return {"ok": False, "reason": "serial_unavailable"}
            if self._full_zero_memory_fault():
                return {"ok": False, "reason": "full_zero_eeprom_fault"}
            if self._neutral_blocks_motion():
                return {"ok": False, "reason": "neutral_locked"}
            try:
                self.commands.put_nowait(command)
            except queue.Full:
                return {"ok": False, "reason": "command_queue_full"}
        return {"ok": True}

    def _module_drive_active(self, module=None):
        """Идёт ли тяга: общая (все колёса) или конкретного колеса."""
        if self.drive_percent != 0:
            return True
        values = getattr(self, "drive_modules", None) or {}
        if module is None and any(percent != 0 for percent in values.values()):
            return True
        if module is not None and values.get(module, 0) != 0:
            return True
        # После потери heartbeat плата сама гасит выход через 650 мс; не держим
        # другие операции заблокированными из-за старой команды экрана.
        now = time.monotonic()
        direct = getattr(self, "servo_commands", None) or {}
        targets = direct.values() if module is None else [direct.get(module, (0, 0.0))]
        return any(value != 0 and now - sent < 0.65 for value, sent in targets)

    def _brake_for_lost_module(self, module):
        """Сохранить fail-closed старой тяги, не связывая одиночный Servo с соседями."""
        with self.lock:
            legacy = self.drive_percent != 0 or any(
                percent != 0 for percent in (getattr(self, "drive_modules", None) or {}).values())
            affected = self._module_drive_active(module)
        return legacy or affected

    def set_enc_mode(self, action, now=None):
        """Режим энкодера всех модулей: em 0/1 или калибровка нуля q.

        em 1 — доводка положения по энкодеру KY-040 (команды em/em на fw30).
        em 0 — руление только по шагам.
        q — при прямом колесе и em=1 принять текущее положение энкодера за ноль.
        """
        if not self.serial_ready.is_set():
            return {"ok": False, "reason": "serial_unavailable"}
        now = time.time() if now is None else now
        with self.lock:
            frames = dict(self.frames)
            drive_active = self._module_drive_active()
        if any(mid not in frames or now - frames[mid][1] >= self.STALE_S for mid in MODULE_TITLES):
            return {"ok": False, "reason": "module_offline"}
        values = [frames[mid][0] for mid in MODULE_TITLES]
        if any(f.get("encMode") is None for f in values):
            return {"ok": False, "reason": "firmware_update_required"}
        if drive_active or any(f.get("moving") or f.get("calib") or f.get("cycle") or f.get("drivePercent") for f in values):
            return {"ok": False, "reason": "module_busy"}
        if action == "calibrate" and any(not f.get("encMode") or not f.get("cal") for f in values):
            return {"ok": False, "reason": "zero_required"}
        command = {"on": b"em 1\n", "off": b"em 0\n", "calibrate": b"q\n"}.get(action)
        if command is None:
            return {"ok": False, "reason": "invalid_action"}
        result = self._queue_motion(command)
        return {"ok": True, "queued": True} if result["ok"] else result

    # Совместимость со старым UI (до переименования pot→enc)
    set_pot_mode = set_enc_mode

    def set_enc_hold(self, action, now=None):
        """Активное непрерывное удержание угла по энкодеру: ``eh 0/1`` (fw30).

        Требует em=1 и откалиброванного энкодера (q при прямом колесе).
        """
        if not self.serial_ready.is_set():
            return {"ok": False, "reason": "serial_unavailable"}
        now = time.time() if now is None else now
        with self.lock:
            frames = dict(self.frames)
            drive_active = self._module_drive_active()
        if any(mid not in frames or now - frames[mid][1] >= self.STALE_S for mid in MODULE_TITLES):
            return {"ok": False, "reason": "module_offline"}
        values = [frames[mid][0] for mid in MODULE_TITLES]
        if any((f.get("firmware") or 0) < ENC_HOLD_FIRMWARE for f in values):
            return {"ok": False, "reason": "firmware_update_required"}
        if action not in {"on", "off"}:
            return {"ok": False, "reason": "invalid_action"}
        if action == "on":
            storage_fault = [mid for mid in MODULE_TITLES if frames[mid][0].get("fullZeroFault") is True]
            if storage_fault:
                return {"ok": False, "reason": "full_zero_eeprom_fault", "modules": storage_fault}
            if drive_active or any(f.get("moving") or f.get("calib") or f.get("cycle")
                                   or (f.get("drivePercent") or 0) != 0 for f in values):
                return {"ok": False, "reason": "module_busy"}
            if any(f.get("encMode") is False for f in values):
                return {"ok": False, "reason": "enc_mode_off"}
            if any(not f.get("enc") or not f.get("cal") for f in values):
                return {"ok": False, "reason": "enc_not_calibrated",
                        "modules": [mid for mid in MODULE_TITLES
                                    if not frames[mid][0].get("enc") or not frames[mid][0].get("cal")]}
            live = [mid for mid in MODULE_TITLES if frames[mid][0].get("liveId")]
            if live:
                return {"ok": False, "reason": "keyboard_active", "modules": live}
            missing = [mid for mid in MODULE_TITLES
                       if (frames[mid][0].get("firmware") or 0) >= ENC_ANGLE_FIRMWARE
                       and frames[mid][0].get("encAngle") is None]
            if missing:
                return {"ok": False, "reason": "enc_angle_unavailable", "modules": missing}
            far = [mid for mid in MODULE_TITLES
                   if frames[mid][0].get("encAngle") is not None
                   and abs(frames[mid][0]["encAngle"] - frames[mid][0]["tgt"]) > ENC_HOLD_MAX_DEG]
            if far:
                return {"ok": False, "reason": "enc_hold_far", "modules": far}
        command = b"eh 1\n" if action == "on" else b"eh 0\n"
        result = self._queue_motion(command)
        return {"ok": True, "queued": True, "encHold": action == "on",
                "potHold": action == "on"} if result["ok"] else result

    set_pot_hold = set_enc_hold

    def calibrate_module(self, module, now=None):
        """Калибровка по оптодатчику одного модуля (FL/FR/RL/RR) или всех (ALL).

        Колесо ищет флажок в пределах ±125° от текущего положения (ход руля
        270°): сначала вправо, затем влево. Команда принимается только при
        выключенной тяге и стоящем модуле. После включения Arduino колёса
        выставляют прямо руками: прошивка не знает, где колесо стоит.
        """
        module = str(module or "").upper()
        if module not in MODULE_TITLES and module != "ALL":
            return {"ok": False, "reason": "invalid_module"}
        if not self.serial_ready.is_set():
            return {"ok": False, "reason": "serial_unavailable"}
        now = time.time() if now is None else now
        with self.lock:
            frames = dict(self.frames)
            drive_active = self._module_drive_active()
        if drive_active:
            return {"ok": False, "reason": "module_busy"}
        targets = list(MODULE_TITLES) if module == "ALL" else [module]
        fresh = {mid: frames[mid][0] for mid in targets
                 if mid in frames and now - frames[mid][1] < self.STALE_S}
        if not fresh:
            return {"ok": False, "reason": "module_offline"}
        if module != "ALL" and module not in fresh:
            return {"ok": False, "reason": "module_offline"}
        if any(frame.get("calib") or frame.get("moving") or frame.get("cycle")
               or (frame.get("drivePercent") or 0) != 0 for frame in fresh.values()):
            return {"ok": False, "reason": "module_busy"}
        command = b"k\n" if module == "ALL" else ("w %s calib\n" % module).encode("ascii")
        result = self._queue_motion(command)
        if not result["ok"]:
            return result
        return {"ok": True, "queued": True, "module": module,
                "offline": sorted(set(targets) - set(fresh))}

    def steer_module(self, module, angle, now=None, *, _full_zero_probe=None):
        """Поставить в очередь только поворот одного откалиброванного модуля."""
        module = str(module or "").upper()
        try:
            angle = float(angle)
        except (TypeError, ValueError):
            return {"ok": False, "reason": "invalid_angle"}
        if module not in MODULE_TITLES:
            return {"ok": False, "reason": "invalid_module"}
        if not math.isfinite(angle) or abs(angle) > self.MAX_STEER_DEG:
            # Предел возвращается в ответе: экран показывает настоящее число,
            # а не зашитое в подписи кнопки.
            return {"ok": False, "reason": "angle_limit", "limit": self.MAX_STEER_DEG}
        if not self.serial_ready.is_set():
            return {"ok": False, "reason": "serial_unavailable"}

        # Ручное руление прерывает автоматический манёвр; собственные команды
        # раннера помечены контекстом и не отменяют сами себя.
        self._cancel_maneuver()
        now = time.time() if now is None else now
        with self.lock:
            entry = self.frames.get(module)
            # Крутить руль можно только у стоящего колеса: прошивка тоже это
            # запрещает («руль заблокирован: включена тяга»), но экран должен
            # получить понятный отказ, а не молчание.
            drive_active = self._module_drive_active(module)
        if drive_active:
            return {"ok": False, "reason": "module_busy"}
        if entry is None or now - entry[1] >= self.STALE_S:
            return {"ok": False, "reason": "module_offline"}
        frame = entry[0]
        if not frame.get("cal"):
            return {"ok": False, "reason": "not_homed"}
        if frame.get("moving") or frame.get("calib") or frame.get("cycle"):
            return {"ok": False, "reason": "module_busy"}
        if (frame.get("firmware") or 0) >= 19 and type(frame.get("scRecent")) is not bool:
            return {"ok": False, "reason": "sc_invalid"}
        if frame.get("scRecent") is True or (isinstance(frame.get("scRpm"), (int, float)) and frame["scRpm"] > 1.0):
            return {"ok": False, "reason": "wheel_moving"}

        # Отдельная команда поворота одного модуля, без команды тяги.
        if _full_zero_probe is not None:
            context = getattr(self, "_full_zero_context", None)
            if not getattr(context, "allowed", False):
                return {"ok": False, "reason": "full_zero_stopped"}
            result = self.full_zero_move_probe(module, _full_zero_probe, angle=angle)
        else:
            command = ("w %s %s\n" % (module, _wire_steer_angle(angle))).encode("ascii")
            result = self._queue_motion(command)
        if not result["ok"]:
            return result
        return {"ok": True, "queued": True, "module": module, "angle": round(angle, 2)}

    def zero_module(self, module, now=None):
        """Назначить текущую позицию программным нулём; мотор не двигается."""
        self._cancel_maneuver()
        module = str(module or "").upper()
        if module not in MODULE_TITLES:
            return {"ok": False, "reason": "invalid_module"}
        if not self.serial_ready.is_set():
            return {"ok": False, "reason": "serial_unavailable"}

        now = time.time() if now is None else now
        with self.lock:
            entry = self.frames.get(module)
            drive_active = self._module_drive_active(module)
        if drive_active:
            return {"ok": False, "reason": "module_busy"}
        if entry is None or now - entry[1] >= self.STALE_S:
            return {"ok": False, "reason": "module_offline"}
        frame = entry[0]
        if frame.get("moving") or frame.get("calib") or frame.get("cycle"):
            return {"ok": False, "reason": "module_busy"}

        # Прошивка принимает zero только на стоящем модуле. Оператор сначала
        # механически выставляет колесо прямо; сервер не запускает калибровочный ход.
        result = self._queue_motion(("w %s zero\n" % module).encode("ascii"))
        if not result["ok"]:
            return result
        return {"ok": True, "queued": True, "module": module}

    def freewheel_module(self, module, free, now=None):
        """Разблокировать (ENA=LOW, free=True) или заблокировать (ENA=HIGH, free=False) руль."""
        module = str(module or "").upper()
        if module not in MODULE_TITLES:
            return {"ok": False, "reason": "invalid_module"}
        if not self.serial_ready.is_set():
            return {"ok": False, "reason": "serial_unavailable"}
        now = time.time() if now is None else now
        with self.lock:
            entry = self.frames.get(module)
            drive_active = self._module_drive_active(module)
        if drive_active:
            return {"ok": False, "reason": "module_busy"}
        if entry is None or now - entry[1] >= self.STALE_S:
            return {"ok": False, "reason": "module_offline"}
        frame = entry[0]
        if (frame.get("firmware") or 0) < 30:
            return {"ok": False, "reason": "firmware_update_required"}
        if frame.get("moving") or frame.get("calib") or frame.get("cycle"):
            return {"ok": False, "reason": "module_busy"}
        # Снимаем тягу перед разблокировкой, чтобы ENA не отключился под моментом
        if free:
            self.drive(0, now)
        command = ("u %s %d\n" % (module, 1 if free else 0)).encode("ascii")
        return self._queue_motion(command)

    def drive_limit_percent(self, now=None):
        """Действующий предел тяги: минимум из присланных платами, не выше сервера.

        Предел задан прошивкой (``DRIVE_MAX_PERCENT``) и приходит в ``@TLM``
        полем ``dmax=``. Платы останавливают мотор по своему пределу, поэтому
        сервер не обещает экрану больше, чем подтвердила самая осторожная из
        четырёх колёс. Пока платы молчат, действует константа.
        """
        now = time.time() if now is None else now
        with self.lock:
            frames = dict(self.frames)
        limits = []
        for module in MODULE_TITLES:
            entry = frames.get(module)
            if entry is None or now - entry[1] >= self.STALE_S:
                continue
            value = entry[0].get("driveMaxPercent")
            if isinstance(value, int) and value > 0:
                limits.append(value)
        limit = min(limits) if limits else MAX_DRIVE_PERCENT
        return max(1, min(int(limit), MAX_DRIVE_PERCENT))

    def servo_drive_status(self, now=None):
        """Только связь и версия платы; руль и тахометр не управляют командой v."""
        now = time.time() if now is None else now
        with self.lock:
            frames = dict(self.frames)
        ready = self.serial_ready.is_set()
        memory_fault = any(entry and entry[0].get("fullZeroFault") is True
                           for entry in frames.values())
        per_module = {}
        for module in MODULE_TITLES:
            entry = frames.get(module)
            if not ready:
                reason = "serial_unavailable"
            elif memory_fault:
                reason = "full_zero_eeprom_fault"
            elif getattr(self, "_full_zero_inhibit", False):
                reason = "full_zero_active"
            elif entry is None or now - entry[1] >= self.DRIVE_STALE_S:
                reason = "module_offline"
            elif ((entry[0].get("firmware") or 0) < DRIVE_DIRECT_FIRMWARE or
                  30 <= (entry[0].get("firmware") or 0) < 35):
                # fw30–34 interpret v as a percentage and ignore the
                # direction suffix; never send a backward request to them.
                reason = "servo_firmware_required"
            else:
                reason = None
            per_module[module] = {"canDrive": reason is None, "reason": reason}
        reason = next((per_module[m]["reason"] for m in MODULE_TITLES
                       if per_module[m]["reason"]), None)
        return {"maxValue": DRIVE_DIRECT_MAX_VALUE, "canDrive": reason is None,
                "reason": reason, "perModule": per_module}

    def drive_status(self, now=None):
        """Готовность тяги: общей (все колёса) и каждого колеса по отдельности.

        Общая тяга не смотрит на углы: колёса — поворотные модули, и ехать можно
        на любом угле (0° — прямо, 45° — краб, 90° — чистый боковой ход).
        Проверяется только то, без чего мотор нельзя включать: связь с платами,
        заданный ноль, остановленный руль и прошивка с командой тяги. Разброс
        углов отдаётся отдельными полями ``aligned``/``spreadDeg`` — для
        подсказки на экране, а не для запрета.
        """
        now = time.time() if now is None else now
        with self.lock:
            frames = dict(self.frames)
            commanded = self.drive_percent
            commanded_modules = dict(getattr(self, "drive_modules", None) or {})
            direct_commands = dict(getattr(self, "servo_commands", None) or {})
        direct_active = any(value and time.monotonic() - sent < 0.65
                            for value, sent in direct_commands.values())
        motors = {}
        reason = ""
        fresh_frames = {}
        for module in MODULE_TITLES:
            entry = frames.get(module)
            if entry is not None and now - entry[1] < self.STALE_S:
                fresh_frames[module] = entry[0]
                motors[module] = entry[0].get("drivePercent")
            else:
                motors[module] = None

        if not self.serial_ready.is_set():
            reason = "serial_unavailable"
        elif any(frame.get("fullZeroFault") is True for frame in fresh_frames.values()):
            reason = "full_zero_eeprom_fault"
        elif getattr(self, "_full_zero_inhibit", False):
            reason = "full_zero_active"
        elif len(fresh_frames) != len(MODULE_TITLES):
            reason = "module_offline"
        elif any(frame.get("drivePercent") is None for frame in fresh_frames.values()):
            reason = "drive_firmware_required"
        elif any(not frame.get("cal") for frame in fresh_frames.values()):
            reason = "not_homed"
        elif any(frame.get("moving") or frame.get("calib") or frame.get("cycle")
                 for frame in fresh_frames.values()):
            reason = "module_busy"

        # Разброс углов — только справка. Раньше он запирал общую тягу
        # («steering_misaligned»), и поехать вбок или по диагонали было нельзя,
        # хотя прошивка это спокойно позволяет: руль уже стоит.
        spread = None
        if len(fresh_frames) == len(MODULE_TITLES):
            angles = [float(frame["deg"]) for frame in fresh_frames.values()]
            spread = round(max(angles) - min(angles), 1)

        # По колесу: своё «можно/нельзя» и понятная причина. Общая ошибка
        # (рассинхрон углов, чужое колесо не на связи) одиночную тягу этого
        # колеса не запрещает — иначе кнопки «вперёд/назад» в карточке стояли
        # бы серыми, пока соседнее колесо не выставлено.
        per_module = {}
        memory_fault = any(entry and entry[0].get("fullZeroFault") is True for entry in frames.values())
        for module in MODULE_TITLES:
            frame = fresh_frames.get(module)
            why = ""
            if not self.serial_ready.is_set():
                why = "serial_unavailable"
            elif getattr(self, "_full_zero_inhibit", False):
                why = "full_zero_active"
            elif frame is None:
                why = "module_offline"
            elif memory_fault:
                why = "full_zero_eeprom_fault"
            elif frame.get("drivePercent") is None:
                why = "drive_firmware_required"
            elif not frame.get("cal"):
                why = "not_homed"
            elif frame.get("calib") or frame.get("cycle") or frame.get("moving"):
                why = "module_busy"
            per_module[module] = {
                "canDrive": not why,
                "reason": why or None,
                "percent": motors.get(module),
                "commandedPercent": commanded_modules.get(module, 0),
                # Значение Servo в промилле шкалы, не физическая скважность.
                "dutyPermille": frame.get("driveDutyPermille") if frame else None,
                "rpm": frame.get("rpm") if frame else None,
                "tach": frame.get("tach") if frame else None,
                "tachHz": frame.get("tachHz") if frame else None,
                # SC отдельно от прежних rpm/tach; v17 даёт счётчик для одометрии.
                "scRpm": frame.get("scRpm") if frame else None,
                "scHz": frame.get("scHz") if frame else None,
                "scPpr": frame.get("scPpr") if frame else None,
                "scCount": frame.get("scCount") if frame else None,
            }

        return {
            "available": self.serial_ready.is_set(),
            "canDrive": not reason,
            "reason": reason or None,
            "maxPercent": self.drive_limit_percent(now),
            "commandedPercent": commanded,
            "commandedModules": commanded_modules,
            "individual": bool(getattr(self, "supports_individual_drive", False)),
            "perModule": per_module,
            "servo": self.servo_drive_status(now),
            "active": any(value not in (None, 0) for value in motors.values()) or direct_active,
            "reportedPercent": motors,
            "reportedDuty": {module: frame.get("driveDutyPermille")
                              for module, frame in fresh_frames.items()},
            "maneuver": self.maneuver_status(now),
            # Справка для экрана: колёса стоят ровно (0°) или под углом.
            # Тягу это не ограничивает — см. drive_status().
            "alignmentToleranceDeg": DRIVE_ANGLE_ALIGNMENT_DEG,
            "aligned": None if spread is None else spread <= DRIVE_ANGLE_ALIGNMENT_DEG,
            "spreadDeg": spread,
        }

    def drive(self, percent, now=None):
        self._cancel_maneuver()
        try:
            percent = float(percent)
        except (TypeError, ValueError):
            return {"ok": False, "reason": "invalid_drive"}
        limit = self.drive_limit_percent(now)
        if not math.isfinite(percent) or abs(percent) > limit:
            return {"ok": False, "reason": "drive_limit", "limit": limit}
        if not self.serial_ready.is_set():
            return {"ok": False, "reason": "serial_unavailable"}

        now = time.time() if now is None else now
        target = int(round(percent))
        if target == 0:
            command = b"b\n"
        else:
            status = self.drive_status(now)
            if not status["canDrive"]:
                return {"ok": False, "reason": status["reason"] or "drive_not_ready"}
            # «t» — тяга; «d» в прошивке — поворот на угол, как в проверенном скетче.
            command = ("t %d\n" % target).encode("ascii")
        with getattr(self, "_commands_lock", nullcontext()):
            if target != 0 and not self.serial_ready.is_set():
                return {"ok": False, "reason": "serial_unavailable"}
            if target != 0 and self._full_zero_memory_fault():
                return {"ok": False, "reason": "full_zero_eeprom_fault"}
            if target != 0 and self._neutral_blocks_motion():
                return {"ok": False, "reason": "neutral_locked"}
            if target == 0:
                # STOP jumps ahead of queued steering/heartbeat commands.
                self._discard_pending_commands()
            try:
                self.commands.put_nowait(command)
            except queue.Full:
                if target != 0:
                    return {"ok": False, "reason": "command_queue_full"}
                self._discard_pending_commands()
                try:
                    self.commands.put_nowait(command)
                except queue.Full:
                    return {"ok": False, "reason": "command_queue_full"}
            with self.lock:
                self.drive_percent = target
                # Общая команда адресована всем колёсам: прежние одиночные
                # значения больше ничего не значат.
                self.drive_modules = {}
                self.servo_commands = {}
                self.drive_last_command = now
        return {"ok": True, "queued": True, "percent": target,
                "maxPercent": limit}

    def drive_module(self, module, percent, now=None):
        """Тяга одного колеса: «t FL 8» уходит только на порт этого колеса.

        В отличие от общей тяги, здесь не требуется выравнивание всех колёс:
        смысл команды — крутить одно колесо (проверка мотора, разворот на
        месте, когда FL/RL едут вперёд, а FR/RR назад). Своё колесо всё равно
        должно быть на связи, с заданным нулём и стоять.
        """
        module = str(module or "").upper()
        if module not in MODULE_TITLES:
            return {"ok": False, "reason": "invalid_module"}
        try:
            percent = float(percent)
        except (TypeError, ValueError):
            return {"ok": False, "reason": "invalid_drive"}
        if not math.isfinite(percent):
            return {"ok": False, "reason": "invalid_drive"}
        limit = self.drive_limit_percent(now)
        if abs(percent) > limit:
            return {"ok": False, "reason": "drive_limit", "limit": limit}
        if not self.serial_ready.is_set():
            return {"ok": False, "reason": "serial_unavailable"}

        now = time.time() if now is None else now
        target = int(round(percent))
        if target != 0:
            with self.lock:
                entry = self.frames.get(module)
                memory_fault = any(item and item[0].get("fullZeroFault") is True
                                   for item in self.frames.values())
            if memory_fault:
                return {"ok": False, "reason": "full_zero_eeprom_fault"}
            if entry is None or now - entry[1] >= self.DRIVE_STALE_S:
                return {"ok": False, "reason": "module_offline"}
            frame = entry[0]
            if frame.get("fullZeroFault") is True:
                return {"ok": False, "reason": "full_zero_eeprom_fault"}
            if frame.get("drivePercent") is None:
                return {"ok": False, "reason": "drive_firmware_required"}
            if not frame.get("cal"):
                return {"ok": False, "reason": "not_homed"}
            if frame.get("calib") or frame.get("cycle") or frame.get("moving"):
                return {"ok": False, "reason": "module_busy"}

        # Имя колеса в команде: прошивка берёт только своё (чужое молча
        # пропускает), а сервер всё равно шлёт её лишь на этот порт.
        command = ("t %s %d\n" % (module, target)).encode("ascii")
        with getattr(self, "_commands_lock", nullcontext()):
            if target != 0 and not self.serial_ready.is_set():
                return {"ok": False, "reason": "serial_unavailable"}
            if target != 0 and self._full_zero_memory_fault():
                return {"ok": False, "reason": "full_zero_eeprom_fault"}
            if target != 0 and self._neutral_blocks_motion():
                return {"ok": False, "reason": "neutral_locked"}
            try:
                self.commands.put_nowait(command)
            except queue.Full:
                return {"ok": False, "reason": "command_queue_full"}
            with self.lock:
                modules = dict(getattr(self, "drive_modules", None) or {})
                modules[module] = target
                self.drive_modules = modules
                direct = dict(getattr(self, "servo_commands", None) or {})
                direct.pop(module, None)
                self.servo_commands = direct
                self.drive_last_command = now
        return {"ok": True, "queued": True, "module": module,
                "percent": target, "maxPercent": limit}

    def drive_servo(self, value, module=None, now=None, direction="forward"):
        """Точное Servo.write; направление выбирается отдельно, без процентов/SC."""
        with getattr(self, "_manual_motion_lock", nullcontext()):
            return self._drive_servo(value, module, now, direction)

    def _drive_servo(self, value, module=None, now=None, direction="forward"):
        if type(value) is not int or not 0 <= value <= DRIVE_DIRECT_MAX_VALUE:
            return {"ok": False, "reason": "invalid_drive"}
        if direction not in ("forward", "backward"):
            return {"ok": False, "reason": "invalid_direction"}
        if module is not None:
            module = str(module).upper()
            if module not in MODULE_TITLES:
                return {"ok": False, "reason": "invalid_module"}
        if not self.serial_ready.is_set():
            return {"ok": False, "reason": "serial_unavailable"}
        if value:
            status = self.servo_drive_status(now)
            selected = status["perModule"][module] if module else status
            if not selected["canDrive"]:
                return {"ok": False, "reason": selected["reason"]}

        # Ручная команда не должна конкурировать с уже запущенным манёвром.
        self._cancel_maneuver()
        if not value and module is None:
            stopped = self.drive(0, now)
            if not stopped.get("ok"):
                return stopped
        else:
            # b работает и на старых платах; для v знак и число не смешиваются.
            direct = ("v %s %d" % (module, value)) if module else ("v %d" % value)
            if direction == "backward":
                direct += " b"
            command = ((direct + "\n") if value else ("b %s\n" % module)).encode("ascii")
            with getattr(self, "_commands_lock", nullcontext()):
                if value and not self.serial_ready.is_set():
                    return {"ok": False, "reason": "serial_unavailable"}
                if value and self._full_zero_memory_fault():
                    return {"ok": False, "reason": "full_zero_eeprom_fault"}
                if value and self._neutral_blocks_motion():
                    return {"ok": False, "reason": "neutral_locked"}
                if value:
                    # При быстром движении ползунка важна последняя команда,
                    # а не очередь из десятков промежуточных значений.
                    self._discard_pending_servo_values(module)
                else:
                    self._discard_pending_drive_for(module)
                try:
                    self.commands.put_nowait(command)
                except queue.Full:
                    if value:
                        return {"ok": False, "reason": "command_queue_full"}
                    # При переполнении останов важнее ожидающих команд.
                    self._discard_pending_commands()
                    try:
                        self.commands.put_nowait(command)
                    except queue.Full:
                        return {"ok": False, "reason": "command_queue_full"}
                with self.lock:
                    direct = dict(getattr(self, "servo_commands", None) or {})
                    if module is None:
                        direct = {mid: (value, time.monotonic()) for mid in MODULE_TITLES}
                        self.drive_percent = 0
                        self.drive_modules = {}
                    elif value:
                        direct[module] = (value, time.monotonic())
                        modules = dict(getattr(self, "drive_modules", None) or {})
                        modules.pop(module, None)
                        self.drive_modules = modules
                    else:
                        direct.pop(module, None)
                        modules = dict(getattr(self, "drive_modules", None) or {})
                        modules.pop(module, None)
                        self.drive_modules = modules
                    self.servo_commands = direct
        result = {"ok": True, "queued": True, "value": value,
                  "direction": direction, "maxValue": DRIVE_DIRECT_MAX_VALUE}
        if module is not None:
            result["module"] = module
        return result

    def stop_drive(self, now=None):
        return self.drive(0, now)

    # Настройки тяги у драйвера ZS-Z11H нет: команда «m» из прошивки убрана, и
    # set_drive_config/direction здесь тоже нет. Тяга — это только проценты
    # (см. drive/drive_module), предел и оформление ШИМ заданы прошивкой.

    # ------------------------------------------------------------- манёвры # #
    def maneuver_status(self, now=None):
        """Состояние последнего манёвра — экран показывает прогресс и итог."""
        if self.maneuvers is None:
            return {"supported": False, "active": False, "state": "idle"}
        status = self.maneuvers.status()
        status["supported"] = True
        return status

    def maneuver_config(self):
        """Пресеты, геометрия шасси и запомненные скорости — для формы экрана."""
        if self.maneuvers is None:
            return {"supported": False}
        payload = self.maneuvers.config_payload()
        payload["supported"] = True
        return payload

    def set_maneuver_config(self, name, values):
        """Правка пресета. Под работающим мотором — отказ (это рывок)."""
        if self.maneuvers is None:
            return {"ok": False, "reason": "control_not_supported"}
        result = self.maneuvers.update_config(name, values)
        if result.get("ok") and self.maneuver_core is not None:
            try:
                self.maneuver_core.save_config(self.maneuvers.config)
            except OSError as exc:        # noqa: BLE001 — диск не должен ронять пульт
                result["warning"] = "не сохранено на диск: %s" % exc
        return result

    def start_maneuver(self, name, now=None):
        """Запустить манёвр: колёса встанут в углы, дальше сервер ведёт сам."""
        with getattr(self, "_manual_motion_lock", nullcontext()):
            if self._neutral_blocks_motion():
                return {"ok": False, "reason": "neutral_locked"}
            return self._start_maneuver(name, now)

    def _start_maneuver(self, name, now=None):
        if self.maneuvers is None:
            return {"ok": False, "reason": "control_not_supported"}
        if name not in self.maneuver_core.MANEUVER_IDS:
            return {"ok": False, "reason": "invalid_maneuver"}
        if self.maneuvers.status()["active"]:
            return {"ok": False, "reason": "maneuver_busy"}
        if not self.serial_ready.is_set():
            return {"ok": False, "reason": "serial_unavailable"}
        status = self.drive_status(now)
        if not status["canDrive"]:
            return {"ok": False, "reason": status["reason"] or "drive_not_ready"}
        if status["active"] or any(value not in (None, 0)
                                   for value in (status.get("reportedPercent") or {}).values()):
            return {"ok": False, "reason": "module_busy"}
        wall = time.time() if now is None else now
        with self.lock:
            frames = {module: entry[0] for module, entry in self.frames.items()
                      if entry is not None and wall - entry[1] < self.DRIVE_STALE_S}
        error = self.maneuver_core.odometry_error(frames)
        if error:
            return {"ok": False, "reason": error}
        if any(frame["scRpm"] > 1.0 for frame in frames.values()):
            return {"ok": False, "reason": "wheel_moving"}
        if any(type(frame.get("brakeId")) is not int for frame in frames.values()):
            return {"ok": False, "reason": "brake_firmware_required"}
        # Каждая плата должна подтвердить именно эту команду STOP, прежде чем
        # манёвр начнёт рулить или подавать тягу. Старый drive=0 не является ACK.
        barrier = self.brake_for_control()
        if not barrier.get("ok"):
            return barrier
        limit = self.drive_limit_percent(now)
        result = self.maneuvers.start(name, time.monotonic(), limit_percent=limit,
                                      brake_id=barrier["brakeId"])
        if result.get("ok"):
            self._note_message("маневр «%s»: цель %.2f" % (
                name, result["maneuver"]["target"]), time.time())
        return result

    def stop_maneuver(self, now=None):
        """Остановить манёвр (кнопка СТОП). Тяга гасится всем колёсам сразу."""
        if self.maneuvers is None:
            return {"ok": False, "reason": "control_not_supported"}
        self.maneuvers.cancel(reason="cancelled")
        self._brake_all()
        return {"ok": True, "maneuver": self.maneuver_status()}

    def _maneuver_tick(self):
        """Один шаг манёвра: кадры телеметрии → руление/тяга → прогресс."""
        runner = self.maneuvers
        if runner is None or not runner.status()["active"]:
            return
        wall = time.time()
        with self.lock:
            frames = {module: entry[0] for module, entry in self.frames.items()
                      if entry is not None and wall - entry[1] < self.DRIVE_STALE_S}
        self._maneuver_context.driving = True
        try:
            runner.tick(time.monotonic(), frames, self._maneuver_steer,
                        self._maneuver_drive)
        finally:
            self._maneuver_context.driving = False
        status = runner.status()
        if status["learned"] and status["state"] == runner.DONE:
            # Прикидка скорости только для рампы и таймаута, не замена SC.
            try:
                self.maneuver_core.save_config(runner.config)
            except OSError:
                pass

    def _maneuver_steer(self, module, angle):
        try:
            return self.steer_module(module, angle)
        except Exception:                 # noqa: BLE001 — манёвр не должен падать
            return {"ok": False, "reason": "command_failed"}

    def _maneuver_drive(self, module, percent):
        try:
            if module is None:
                return self.drive(percent)
            return self.drive_module(module, percent)
        except Exception:                 # noqa: BLE001 — см. выше
            return {"ok": False, "reason": "command_failed"}

    def _cancel_maneuver(self, reason="manual"):
        """Ручная тяга, СТОП или потеря колеса отменяют манёвр."""
        if self.maneuvers is None or getattr(self._maneuver_context, "driving", False):
            return
        if self.maneuvers.status()["active"]:
            self.maneuvers.cancel(reason=reason)

    def _discard_pending_commands(self):
        while True:
            try:
                self.commands.get_nowait()
            except queue.Empty:
                break
            else:
                self.commands.task_done()
        with self.lock:
            links = list((getattr(self, "links", None) or {}).values())
        for link in links:
            while True:
                try:
                    link.commands.get_nowait()
                except queue.Empty:
                    break
                else:
                    link.commands.task_done()

    @staticmethod
    def _filter_queue(pending, keep):
        """Удалить устаревшие команды, не теряя остальные элементы очереди."""
        with pending.mutex:
            old = list(pending.queue)
            kept = [command for command in old if keep(command)]
            removed = len(old) - len(kept)
            if not removed:
                return
            pending.queue.clear()
            pending.queue.extend(kept)
            pending.unfinished_tasks -= removed
            if pending.unfinished_tasks == 0:
                pending.all_tasks_done.notify_all()
            pending.not_full.notify_all()

    @staticmethod
    def _is_servo_value(command):
        """Прямая ненулевая команда Servo, не STOP и не старый протокол t."""
        return bytes(command).split()[:1] == [b"v"]

    def _discard_pending_servo_values(self, module):
        """Оставить только новейшее значение, не удаляя тормоз и другие команды.

        Индивидуальная команда не удаляет общий v из общей очереди: он нужен
        остальным колёсам. На каждом порту устаревшие v также объединяются
        при раздаче, поэтому новая команда победит и на выбранном колесе.
        """
        def keep(command):
            if not self._is_servo_value(command):
                return True
            target = self._command_module(command)
            return module is not None and target != module

        self._filter_queue(self.commands, keep)

    def _discard_pending_drive_for(self, module):
        """Ноль одного колеса вытесняет его старые команды, но не соседей."""
        def is_drive(command):
            return bytes(command).split()[:1] in ([b"v"], [b"t"], [b"b"])

        def keep_global(command):
            if not is_drive(command):
                return True
            target = self._command_module(command)
            # Общая тяга затронула бы и останавливаемое колесо.
            return target is not None and target != module

        self._filter_queue(self.commands, keep_global)
        with self.lock:
            links = list((getattr(self, "links", None) or {}).values())
        for link in links:
            if module in (link.modules or ({link.module} if link.module else set())):
                # Shared USB queues also contain commands for the other wheel.
                self._filter_queue(link.commands, lambda command: (
                    not is_drive(command) or
                    (self._command_module(command) is not None and
                     self._command_module(command) != module)))

    def inhibit_neutral_fault(self):
        """Неизвестная нейтраль после рестарта: блокировать движение и тормозить."""
        # Serialize with a maneuver that began just before the orphaned
        # telemetry arrived; it must not wake up after the interlock is cleared.
        with getattr(self, "_manual_motion_lock", nullcontext()):
            self._cancel_maneuver("neutral_fault")
            with getattr(self, "_commands_lock", nullcontext()):
                self._neutral_inhibit = True
                self._brake_all()

    def keyboard_live(self, brake_id, sequence, percent, angles, deadline):
        """Queue an expiring live-steering heartbeat to each identified v20 board.

        Only the keyboard lease calls this; ordinary steering and traction keep
        their existing interlocks. A partial queue failure immediately brakes all.
        """
        if (type(brake_id) is not int or not 0 < brake_id < 0x7FFFFFFF or
                type(sequence) is not int or not 0 < sequence < 0x7FFFFFFF or
                not isinstance(angles, dict) or set(angles) != set(MODULE_TITLES) or
                any(isinstance(a, bool) or not isinstance(a, (int, float)) or
                    not math.isfinite(a) or abs(a) > self.MAX_STEER_DEG for a in angles.values())):
            return {"ok": False, "reason": "payload"}
        individual = isinstance(percent, dict)
        if individual:
            # The only mixed-sign keyboard pattern is a symmetric pivot. Do
            # not accept an arbitrary wheel map or silently omit a board.
            if (set(percent) != set(MODULE_TITLES) or
                    any(type(v) is not int or v == 0 or abs(v) > self.drive_limit_percent()
                        for v in percent.values()) or
                    percent["FL"] != percent["RL"] or percent["FR"] != percent["RR"] or
                    percent["FL"] != -percent["FR"]):
                return {"ok": False, "reason": "payload"}
            wheel_percents = dict(percent)
        else:
            if type(percent) is not int or percent == 0 or abs(percent) > self.drive_limit_percent():
                return {"ok": False, "reason": "payload"}
            wheel_percents = {module: percent for module in MODULE_TITLES}
        if not isinstance(deadline, (int, float)) or not math.isfinite(deadline) or deadline <= time.monotonic():
            return {"ok": False, "reason": "command_expired"}
        with getattr(self, "_commands_lock", nullcontext()):
            if deadline <= time.monotonic():
                return {"ok": False, "reason": "command_expired"}
            if self._neutral_blocks_motion():
                return {"ok": False, "reason": "neutral_locked"}
            if not self.serial_ready.is_set():
                return {"ok": False, "reason": "serial_unavailable"}
            now = time.time()
            with self.lock:
                links = self._modules_to_links()
                frames = dict(self.frames)
            if not self._all_modules_found():
                self._brake_all()
                return {"ok": False, "reason": "module_offline"}
            if any(m not in frames or now - frames[m][1] >= self.DRIVE_STALE_S for m in MODULE_TITLES):
                self._brake_all()
                return {"ok": False, "reason": "module_offline"}
            if any(frames[m][0].get("fullZeroFault") is True for m in MODULE_TITLES):
                self._brake_all()
                return {"ok": False, "reason": "full_zero_eeprom_fault"}
            if any((frames[m][0].get("firmware") or 0) < 20 or
                   type(frames[m][0].get("liveId")) is not int or
                   type(frames[m][0].get("liveSeq")) is not int for m in MODULE_TITLES):
                self._brake_all()
                return {"ok": False, "reason": "live_firmware_required"}
            for module in MODULE_TITLES:
                # Адресуем команду конкретному колесу в порт: на двойном модуле fw30+
                # один порт сидит на оба колеса — прошивка сама разберётся по имени.
                # На старых одноканальных прошивках имя снимает _command_for_link.
                command = ("j %s %d %d %d %s\n" % (module, brake_id, sequence, wheel_percents[module],
                                                    _wire_steer_angle(angles[module]))).encode("ascii")
                command = self._command_for_link(command, links[module])
                try:
                    links[module].commands.put_nowait(_ExpiringCommand(command, deadline))
                except queue.Full:
                    self._brake_all()
                    return {"ok": False, "reason": "command_queue_full"}
            with self.lock:
                self.drive_percent = 0 if individual else percent
                self.drive_modules = wheel_percents if individual else {}
                self.servo_commands = {}
                self.drive_last_command = now
        return {"ok": True, "queued": True, "percent": percent}

    def finish_neutral(self):
        """Вызывается только после подтверждения b на всех платах."""
        with getattr(self, "_commands_lock", nullcontext()):
            self._neutral_inhibit = False

    def brake_for_keyboard(self):
        """Cancel steering as well as traction before replanning keyboard input."""
        if not self.serial_ready.is_set():
            # Even with incomplete discovery, stop both axes on every already
            # identified board. Unidentified ports must not receive commands.
            self._brake_all(stop_steering=True)
            return {"ok": False, "reason": "serial_unavailable"}
        with getattr(self, "_commands_lock", nullcontext()):
            self._discard_pending_commands()
            with self.lock:
                links = [link for link in (getattr(self, "links", None) or {}).values() if link.module]
                self.drive_percent = 0
                self.drive_modules = {}
                self.servo_commands = {}
                self.drive_last_command = 0.0
            self._brake_id = (getattr(self, "_brake_id", 0) % 0x7FFFFFFE) + 1
            brake_id = self._brake_id
            # One small write preserves the protocol order. fw21 suppresses
            # the routine pause log for 's q'; fw20 accepts it as ordinary 's'.
            command = ("s q\nb %d\n" % brake_id).encode("ascii")
            for link in links:
                try:
                    link.commands.put_nowait(command)
                except queue.Full:
                    self._brake_all(stop_steering=True)
                    return {"ok": False, "reason": "command_queue_full"}
        return {"ok": True, "brakeId": brake_id}

    def brake_for_control(self):
        """Queue a uniquely identified brake and return the ID to be confirmed.

        A plain zero command is not proof that every wheel applied it:
        telemetry can predate the request, or acknowledge an older brake.
        """
        if not self.serial_ready.is_set():
            self._brake_all()
            return {"ok": False, "reason": "serial_unavailable"}
        with getattr(self, "_commands_lock", nullcontext()):
            self._brake_id = (getattr(self, "_brake_id", 0) % 0x7FFFFFFE) + 1
            brake_id = self._brake_id
            self._brake_all(brake_id)
        return {"ok": True, "brakeId": brake_id}

    def _brake_all(self, brake_id=None, *, stop_steering=False):
        """Тормоз на все порты; старый heartbeat не должен идти после СТОП."""
        with getattr(self, "_commands_lock", nullcontext()):
            self._discard_pending_commands()
            with self.lock:
                # A configured port can still be unidentified (or be a lidar).
                # Even emergency commands must not be written to that port.
                links = [link for link in (getattr(self, "links", None) or {}).values() if link.module]
                self.drive_percent = 0
                self.drive_modules = {}
                self.servo_commands = {}
                self.drive_last_command = 0.0
            command = ("b %d\n" % brake_id).encode("ascii") if brake_id is not None else b"b\n"
            if stop_steering:
                command = b"s q\n" + command
            for link in links:
                try:
                    link.commands.put_nowait(command)
                except queue.Full:
                    pass

    def _fanout_commands(self):
        """Раздать команды из общей очереди по открытым портам."""
        with getattr(self, "_commands_lock", nullcontext()):
            self._fanout_commands_locked()

    def _command_for_link(self, command, link):
        """Подготовить команду к отправке в конкретный link.

        На fw30+ (двойной модуль) команда должна дойти с именем колеса
        (``w FL 12.5``) — прошивка сама решает, к какому из двух колёс
        на этом порту она относится. На старых одноканальных прошивках
        (fw22-29) в порту одно колесо и лишнее имя ломает парсер
        (``strcmp_P("w")`` не совпадёт с ``"FL"``) — снимаем его.
        """
        if getattr(link, "dual_firmware", False):
            return command
        try:
            text = bytes(command).decode("ascii")
        except (UnicodeDecodeError, AttributeError):
            return command
        # Режим/удержание датчика: fw30 говорит `em`/`eh`, старые
        # одноканальные прошивки (fw22-29) — `pm`/`ph`. Переводим на лету,
        # иначе одноканальное колесо молча игнорирует команду.
        head, _, args = text.partition(" ")
        if head in {"em", "eh"} and args.strip() in {"0", "1"}:
            return ("%s %s\n" % ({"em": "pm", "eh": "ph"}[head], args.strip())).encode("ascii")
        # Адресные команды: <cmd> <COL> <args...> → <cmd> <args...>
        first_space = text.find(" ")
        if first_space <= 0:
            return command
        head = text[:first_space]
        tail = text[first_space + 1:]
        if head in {"w", "t", "u", "j", "v", "b", "zq"}:
            col_end = tail.find(" ")
            if col_end < 0:
                # "<cmd> <COL>\n" — без аргументов; превращаем в "<cmd>\n".
                col_token = tail.rstrip("\r\n")
                if col_token in MODULE_TITLES:
                    return (head + "\n").encode("ascii")
                return command
            col_token = tail[:col_end]
            if col_token in MODULE_TITLES:
                return (head + " " + tail[col_end + 1:]).encode("ascii")
        return command

    def _fanout_commands_locked(self):
        while True:
            try:
                command = self.commands.get_nowait()
            except queue.Empty:
                return
            else:
                self.commands.task_done()
            target = self._command_module(command)
            with self.lock:
                links = list((getattr(self, "links", None) or {}).values())
            any_link_for_target = False
            for link in links:
                link_modules = link.modules or ({link.module} if link.module else set())
                if target and target in link_modules:
                    any_link_for_target = True
                    break
            if target and not any_link_for_target:
                self._note_message(
                    "%s: команда «%s» не доставлена — порт колеса не на связи"
                    % (target, bytes(command).decode("ascii", "ignore").strip()),
                    time.time())
                continue
            for link in links:
                if not link.modules and not link.module:
                    # Порт ещё (или уже) не опознан как колесо: писать в него
                    # нельзя — на том же USB может быть лидар, а команды уходят
                    # прямо в его UART (см. _link_worker).
                    continue
                link_modules = link.modules or ({link.module} if link.module else set())
                if target and target not in link_modules:
                    continue
                try:
                    routed = self._command_for_link(command, link)
                    if self._is_servo_value(routed):
                        # У каждого колеса своя очередь: старая скорость не
                        # должна задерживать или вытеснять новую.
                        # On a dual board, coalescing a value for FR must not
                        # erase the pending FL value (or a broadcast needed by FL).
                        self._filter_queue(link.commands, lambda queued: (
                            not self._is_servo_value(queued) or
                            (getattr(link, "dual_firmware", False) and target is not None
                             and self._command_module(queued) != target)))
                    link.commands.put_nowait(routed)
                except queue.Full:
                    label = (next(iter(link.modules)) if link.modules else link.module) or "?"
                    self._note_message(
                        "%s: очередь USB переполнена, команда «%s» не доставлена"
                        % (label, bytes(command).decode("ascii", "ignore").strip()),
                        time.time())

    def _wire_link_command(self, link, command):
        """Wrap each fw34 command in one CRC-protected packet for both channels."""
        if not getattr(link, "paired_commands", False):
            return command
        modules = link.modules or ({link.module} if link.module else set())
        if modules & {"FL", "FR"} and not modules & {"RL", "RR"}:
            pair = ("FL", "FR")
        elif modules & {"RL", "RR"} and not modules & {"FL", "FR"}:
            pair = ("RL", "RR")
        else:
            raise ValueError("неопределённая пара колёс для пакета")
        packets = []
        for line in bytes(command).splitlines():
            line = line.strip()
            if not line:
                continue
            if len(line) >= 80 or b"|" in line or any(c < 32 or c > 126 for c in line):
                raise ValueError("недопустимая команда колёс")
            target = self._command_module(line)
            if target is not None and target not in pair:
                raise ValueError("команда адресована другой плате")
            slots = [b"-", b"-", b"-"]
            slots[pair.index(target) if target is not None else 2] = line
            payload = b"@C " + b"|".join(slots)
            packet = payload + (" %04X\n" % crc16(payload)).encode("ascii")
            if len(packet) > 191:
                raise ValueError("слишком длинный пакет колёс")
            packets.append(packet)
        wire = b"".join(packets)
        deadline = getattr(command, "deadline", None)
        return _ExpiringCommand(wire, deadline) if deadline is not None else wire

    @staticmethod
    def _write_link_command(dev, command):
        deadline = getattr(command, "deadline", None)
        if deadline is not None and time.monotonic() > deadline:
            return
        # There is exactly one writer per port. Serial writes preserve their
        # order; tcdrain()/flush() after every short command only adds a
        # blocking round trip and cannot confirm that the board applied it.
        written = dev.write(command)
        if written != len(command):
            raise OSError("неполная запись команды в USB")

    def _link_write(self, link, dev):
        """Drain pending commands; also used by focused queue tests."""
        while True:
            try:
                command = link.commands.get_nowait()
            except queue.Empty:
                return
            try:
                self._write_link_command(dev, self._wire_link_command(link, command))
            finally:
                link.commands.task_done()

    def _link_writer(self, link, dev):
        """Send immediately, independently of the blocking telemetry reader."""
        try:
            while not link.writer_stop.is_set() and not self._stop:
                try:
                    command = link.commands.get(timeout=0.1)
                except queue.Empty:
                    continue
                try:
                    if not link.writer_stop.is_set() and not self._stop:
                        self._write_link_command(dev, self._wire_link_command(link, command))
                finally:
                    link.commands.task_done()
        except Exception as exc:  # noqa: BLE001 — reader will close and reconnect
            link.writer_error = exc
            try:
                dev.cancel_read()
            except Exception:  # noqa: BLE001 — read timeout still wakes the reader
                pass

    def _assigned_module(self, path):
        real = os.path.realpath(path)
        return next((m for m, p in getattr(self, "module_ports", {}).items()
                     if os.path.realpath(p) == real), None)

    @staticmethod
    def _device_fingerprint(path):
        try:
            st = os.stat(path)
            return (st.st_dev, st.st_ino, st.st_rdev, st.st_ctime_ns)
        except OSError:
            return None

    def _begin_discovery_stop_locked(self, reason, latch=False):
        """Invalidate routing atomically with readers, dispatch and enqueue."""
        self._discovery_stops += 1
        self.serial_ready.clear()
        if latch:
            with self.lock:
                if not self.identity_fault:
                    self.identity_fault = reason
                self.frames.clear()
        self._discard_pending_commands()

    def _discovery_stop(self, reason, *, latch=False, begun=False):
        """Block new commands and stop every *identified* board on a topology fault."""
        if not begun:
            with self._commands_lock:
                self._begin_discovery_stop_locked(reason, latch)
        # Do not hold _commands_lock while waiting for the maneuver lock: its
        # tick can itself be trying to enqueue a command under _commands_lock.
        try:
            self._cancel_maneuver("usb_identity")
        finally:
            with self._commands_lock:
                self._discard_pending_commands()
                with self.lock:
                    links = [link for link in self.links.values()
                             if link.module or link in getattr(self, "_duplicate_links", ())]
                    self.drive_percent = 0
                    self.drive_modules = {}
                    self.servo_commands = {}
                    self.drive_last_command = 0.0
                for link in links:
                    try:
                        link.commands.put_nowait(b"s q\nb\n")
                    except queue.Full:
                        pass
                self._discovery_stops -= 1
        self._note_status("error" if latch else "warn", reason)

    def _refresh_auto_readiness(self):
        """Motion waits for every current USB candidate to be classified."""
        if not self.auto_discovery:
            return
        with self._commands_lock:
            with self.lock:
                links = list(self.links.values())
                by_device = {link.device: link for link in links}
                candidates = list(self.candidates)
                unknown = dict(self._unknown_devices)
                bms_results = dict(self._bms_results)
                fault = self.identity_fault
                legacy = any(link.legacy_wheel for link in links)
                known = any(link.module for link in links)
            identities = {(os.path.realpath(path), self._device_fingerprint(path)) for path in candidates}
            resolved = all(not link.module or (link.device, link.fingerprint) in identities for link in links)
            for path in candidates:
                real = os.path.realpath(path)
                link = by_device.get(real)
                if link is not None and link.module:
                    continue
                fingerprint = self._device_fingerprint(path)
                if (fingerprint is None or unknown.get(real) != fingerprint or
                        real not in bms_results or bms_results[real][0] != fingerprint):
                    resolved = False
                    break
            bms_count = sum(1 for real, fingerprint in identities
                            if real in bms_results and bms_results[real] == (fingerprint, True))
            if known and resolved and bms_count <= 1 and not legacy and not fault and not self._discovery_stops:
                self.serial_ready.set()
            else:
                self.serial_ready.clear()

    def _operator_assigned_bms(self, real):
        """Порт, который оператор назначил BMS в ``.env`` (страница «Устройства»).

        В master-режиме порты колёс задаются вручную (``RC_WHEEL_PORTS``), и
        владелец колёс перечисляет только их. Порт BMS в этот список не входит,
        поэтому в пассивную проверку USB он не попадал никогда — а опрос BMS
        требовал именно её: назначение сохранялось, а данных не было.

        Явное назначение в ``.env`` — подтверждение оператора. Тип устройства
        по-прежнему доказывают сами ответы JBD (два верных кадра), а не VID/PID:
        чужие порты — колесо, лидар, принтер — здесь запрещены.
        """
        try:
            from robot_control.device_ports import role_port, wheel_ports
            from robot_control.printer import printer_reserved_ports
        except Exception:                     # noqa: BLE001 — без настроек отказ
            return False
        if not real:
            return False
        assigned = role_port("bms")
        if not assigned or os.path.realpath(assigned) != real:
            return False
        if real in {os.path.realpath(p) for p in wheel_ports() if p}:
            return False
        lidar = role_port("lidar")
        if lidar and os.path.realpath(lidar) == real:
            return False
        if real in {os.path.realpath(p) for p in printer_reserved_ports()}:
            return False
        try:
            from robot_control.device_ports import SENSOR_ENV_KEY, env_value
            sensors = env_value(SENSOR_ENV_KEY)
        except Exception:                     # noqa: BLE001 — без настроек модуля датчиков
            sensors = ""
        if sensors and os.path.realpath(sensors) == real:
            return False
        if real in getattr(self, "_manual_lidar_probes", set()):
            return False
        links = getattr(self, "links", None) or {}
        if any(link.device == real for link in links.values()):
            return False
        return real not in {os.path.realpath(p) for p in (getattr(self, "_spawning", None) or ())}

    def manual_bms_port_allowed(self, path):
        """Only the selected, non-lidar port may receive JBD.

        Порт уже проверен владельцем колёс пассивно (в нём не колесо и не
        лидар) либо оператор назначил его BMS в ``.env`` — тогда устройство
        подтверждают ответы JBD, а не молчание или VID/PID.
        """
        real = os.path.realpath(path)
        fingerprint = self._device_fingerprint(path)
        with self.lock:
            result = self._bms_results.get(real)
            checked = self._unknown_devices.get(real) == fingerprint
            allowed = bool(checked) or self._operator_assigned_bms(real)
            return bool(fingerprint is not None and allowed and
                        real not in getattr(self, "_manual_lidar_probes", set()) and
                        (result is None or result == (fingerprint, True)))

    def manual_printer_port_allowed(self, path):
        """Only a currently passively checked, unclassified UART may be offered.

        Silence is not proof of a printer: this does not classify the port or
        relax the wheel-discovery motion interlock. The operator must also
        physically identify the USB-UART before any printer bytes are sent.
        """
        real = os.path.realpath(path)
        fingerprint = self._device_fingerprint(path)
        with self.lock:
            result = self._bms_results.get(real)
            occupied = any(link.device == real for link in self.links.values())
            spawning = any(os.path.realpath(p) == real for p in self._spawning)
            return bool(fingerprint is not None and
                        real not in getattr(self, "_manual_lidar_probes", set()) and
                        self._unknown_devices.get(real) == fingerprint and
                        not (result and result[0] == fingerprint) and
                        not occupied and not spawning)

    def operator_assignment_allowed(self, path, role):
        """Новое назначение порта оператором на странице «Устройства».

        ``operator_assigned_port_allowed`` требует, чтобы порт уже лежал в .env
        под этой ролью. Для назначения это замкнутый круг: запись в .env идёт
        только после проверки, а проверка ждала запись. Поэтому здесь само
        назначение и есть подтверждение оператора, а сверяется лишь то, что
        известно до записи: порт существует, USB-отпечаток читается, это не
        порт колеса и не порт лидара, и прямо сейчас его никто не читает.
        Тип устройства по молчанию или VID/PID по-прежнему не угадывается.
        """
        if not path or not role:
            return False
        try:
            from robot_control.device_ports import role_port, wheel_ports
        except Exception:                     # noqa: BLE001 — без конфигурации: отказ
            return False
        real = os.path.realpath(path)
        if not os.path.exists(path) or self._device_fingerprint(path) is None:
            return False
        wheels = {os.path.realpath(p) for p in wheel_ports() if p}
        if real in wheels:
            return False
        lidar = role_port("lidar")
        if lidar and os.path.realpath(lidar) == real and role != "lidar":
            return False
        with self.lock:
            occupied = any(link.device == real for link in self.links.values())
            spawning = any(os.path.realpath(p) == real for p in self._spawning)
        return not (occupied or spawning)

    def operator_assigned_port_allowed(self, path, role):
        """Explicit manual assignment is the operator's confirmation for one role.

        Used only where the operator personally assigned the port on the
        Devices screen (BMS, printer, lidar) and the assignment is already
        saved. The port must still be present, must not be one of the wheel
        ports and must not be opened as a wheel. Silence/VID/PID are never
        treated as proof of the device type.
        """
        if not path or not role:
            return False
        try:
            from robot_control.device_ports import role_port
        except Exception:                     # noqa: BLE001 — without config: deny
            return False
        assigned = role_port(role)
        if not assigned:
            return False
        if os.path.realpath(assigned) != os.path.realpath(path):
            return False
        return self.operator_assignment_allowed(path, role)

    def reserve_manual_lidar_probe(self, path, fingerprint):
        """Prevent a passive rescan while the explicit, locked LDS test runs."""
        real = os.path.realpath(path)
        with self.lock:
            occupied = any(link.device == real for link in self.links.values())
            spawning = any(os.path.realpath(p) == real for p in self._spawning)
            present = any(os.path.realpath(p) == real for p in self.candidates)
            if (not self.auto_discovery or self._stop or self._hold_ports or not present or
                    fingerprint is None or self._device_fingerprint(path) != fingerprint or
                    self._unknown_devices.get(real) != fingerprint or
                    self._bms_results.get(real) is not None or occupied or spawning or
                    real in self._manual_lidar_probes):
                return False
            self._manual_lidar_probes.add(real)
            return True

    def manual_lidar_probe_allowed(self, path, fingerprint):
        real = os.path.realpath(path)
        with self.lock:
            return bool(not self._stop and not self._hold_ports and
                        real in self._manual_lidar_probes and
                        any(os.path.realpath(p) == real for p in self.candidates) and
                        self._device_fingerprint(path) == fingerprint and
                        self._unknown_devices.get(real) == fingerprint and
                        self._bms_results.get(real) is None and
                        not any(link.device == real for link in self.links.values()))

    def confirm_manual_lidar(self, path, fingerprint):
        """Publish an LDS identity only after the caller verified CRC frames."""
        real = os.path.realpath(path)
        with self.lock:
            if (self._stop or self._hold_ports or fingerprint is None or
                    real not in self._manual_lidar_probes or
                    not any(os.path.realpath(p) == real for p in self.candidates) or
                    self._device_fingerprint(path) != fingerprint or
                    self._unknown_devices.get(real) != fingerprint or
                    self._bms_results.get(real) is not None or
                    any(link.device == real for link in self.links.values())):
                return False
            self._bms_results[real] = (fingerprint, False)
        self._publish_auto_discovery()
        self._refresh_auto_readiness()
        return True

    def release_manual_lidar_probe(self, path):
        with self.lock:
            self._manual_lidar_probes.discard(os.path.realpath(path))

    def forget_manual_bms_port(self, path):
        """A deselected BMS must not keep an old classification alive."""
        real = os.path.realpath(path)
        with self.lock:
            result = self._bms_results.get(real)
            removed = bool(result and result[1] is True)
            if removed:
                self._bms_results.pop(real, None)
        if removed:
            self._discovery_stop("Изменён выбранный порт BMS: USB проверяются заново")
        self._publish_auto_discovery()
        self._refresh_auto_readiness()

    def passively_checked_unknown_ports(self):
        """Ports already passively checked for wheels (no probe is initiated)."""
        if not self.auto_discovery:
            return []
        with self.lock:
            candidates = list(self.candidates)
            unknown = dict(self._unknown_devices)
        return [path for path in candidates if self._device_fingerprint(path) is not None
                and unknown.get(os.path.realpath(path)) == self._device_fingerprint(path)]

    def peripheral_identities(self):
        with self.lock:
            candidates = list(self.candidates)
            results = dict(self._bms_results)
        return {path: results[os.path.realpath(path)][1] for path in candidates
                if os.path.realpath(path) in results and
                results[os.path.realpath(path)][0] == self._device_fingerprint(path)}

    def confirm_manual_bms(self, path, fingerprint):
        """Record both validated JBD replies, without overriding a lidar."""
        real = os.path.realpath(path)
        with self.lock:
            checked = self._unknown_devices.get(real) == fingerprint
            if (fingerprint is None or
                    not (checked or self._operator_assigned_bms(real)) or
                    self._device_fingerprint(path) != fingerprint or
                    self._bms_results.get(real) == (fingerprint, False)):
                return False
            self._unknown_devices[real] = fingerprint
            self._bms_results[real] = (fingerprint, True)
        self._publish_auto_discovery()
        self._refresh_auto_readiness()
        return True

    def _publish_auto_discovery(self):
        """Publish positively identified peripherals and still-unknown ports."""
        if not self.auto_discovery or self.publish_discovery is None:
            return
        with self._publish_lock:
            with self.lock:
                candidates = list(self.candidates)
                unknown = dict(self._unknown_devices)
                checked = dict(self._bms_results)
            entries = []
            for path in candidates:
                real = os.path.realpath(path)
                fingerprint = self._device_fingerprint(path)
                if fingerprint is not None and unknown.get(real) == fingerprint:
                    result = checked.get(real)
                    is_bms = result[1] if result and result[0] == fingerprint else None
                    entries.append((path, fingerprint, is_bms))
            try:
                self.publish_discovery(entries)
            except Exception as exc:  # no allowlist is safer than a guessed port
                self.last_error = "Не удалось опубликовать результаты USB-поиска: %s" % exc

    def _link_line(self, link, line):
        if (line or "").startswith("@Z "):
            ack = parse_full_zero_reply(line)
            with self.lock:
                ack_mod = ack.get("module") if isinstance(ack, dict) else None
                link_mods = link.modules if link.modules else ({link.module} if link.module else set())
                if (not ack or not link_mods or ack_mod not in link_mods or
                        self.links.get(link.path) is not link or
                        ack["id"] != getattr(self, "_full_zero_request_id", 0)):
                    return False
                entry = self.frames.get(ack_mod)
                if not entry or (entry[0].get("firmware") or 0) < 23:
                    return False
                self._full_zero_acks[ack_mod] = ack
            return True
        if not getattr(self, "auto_discovery", False):
            module = self._assigned_module(link.path)
            if module is None or not self.feed(line, module=module):
                return False
            with self.lock:
                fresh = (module not in link.modules)
                link.modules.add(module)
                if link.module is None:
                    link.module = module
                self.modules[module] = link.path
                if self.port is None:
                    self.port = link.path
            self.serial_ready.set()
            if fresh:
                self._note_status("ok", "мастер на связи: %s · колесо %s" % (link.path, module))
            return True

        # fw22 role and state are both inside the same validated CRC frame.
        frame = parse_master_line(line)
        if frame is None or (frame.get("firmware") or 0) < 22:
            # Identify older wheel protocols only to reserve the port, never to
            # assign a position or send it a command. An unprotected old frame
            # can at worst block motion; it can never enable it.
            legacy = parse_master_line(line, module=link.module or "FL")
            if legacy and (legacy.get("firmware") or 0) < 22:
                if link.module and not self.identity_fault:
                    self._discovery_stop("%s: изменилась прошивка/роль колеса" % link.path, latch=True)
                elif not link.legacy_wheel:
                    link.legacy_wheel = True
                    self._discovery_stop("%s: старая прошивка колеса; обновите до fw22" % link.path)
                return True
            text = (line or "").strip()
            if (link.module or link.legacy_wheel) and text.startswith("# "):
                self._note_message(text[2:], time.time())
            return False

        module = frame["mod"]
        fw = frame.get("firmware") or 0
        is_dual = fw >= 30
        fault = ""
        fresh_module = False
        memory_fault_started = False
        memory_fault_epoch = 0
        with self._commands_lock:
            with self.lock:
                # Определяем, новый ли это модуль на данном порту
                fresh_module = module not in link.modules
                # На двойном порту (fw30+) один порт может объявить два модуля —
                # это не ошибка «роль изменилась», а нормальный режим.
                if not is_dual and link.module and link.module != module:
                    fault = "%s: роль колеса изменилась %s → %s" % (link.path, link.module, module)
                elif fw >= 34 and link.modules and not (link.modules | {module} <= {"FL", "FR"} or
                                                        link.modules | {module} <= {"RL", "RR"}):
                    fault = "%s: несовместимые роли каналов одной платы" % link.path
                elif link.modules and getattr(link, "paired_commands", False) != (fw >= 34):
                    fault = "%s: изменилась версия протокола на открытом порту" % link.path
                elif link.legacy_wheel and fw >= 22:
                    fault = "%s: прошивка изменилась на открытом порту" % link.path
                else:
                    # Проверяем дубликат: тот же модуль на ДРУГОМ порту
                    duplicate = None
                    for other in self.links.values():
                        if other is not link and module in other.modules:
                            duplicate = other.path; break
                    if duplicate:
                        fault = "Два порта сообщают %s: %s и %s" % (module, duplicate, link.path)
                        # Опознаём лишний порт только для STOP: в
                        # _modules_to_links он не попадает, чтобы не перехватить
                        # маршрутизацию у настоящего владельца роли.
                        self._duplicate_links.add(link)
                if not fault:
                    # Сравниваем с ПРЕДЫДУЩИМ кадром до подмены: иначе
                    # old_frame — это сам новый кадр и переход fault 0→1
                    # никогда не детектируется.
                    old_frame = self.frames.get(module)
                    link.dual_firmware = is_dual
                    link.paired_commands = fw >= 34
                    if is_dual and not getattr(link, "encoders_attached", False):
                        # fw30 держит прерывания KY-040 выключенными до «e1»:
                        # без этого em/eh отвечают «Сначала e1» и «Режим
                        # энкодера» из UI никогда не включается. Шлём один раз
                        # на открытие порта — повторный e1 обнулил бы
                        # enc_calibrated вместе с уже найденным нулём.
                        try:
                            link.commands.put_nowait(b"e1\n")
                        except queue.Full:
                            pass  # retry on the next valid frame
                        else:
                            link.encoders_attached = True
                    link.modules.add(module)
                    if link.module is None:
                        link.module = module  # совместимость со старым кодом
                    self.modules[module] = link.path
                    # При уже зафиксированной ошибке идентичности кадр не
                    # сохраняем: иначе лишний порт «подтверждает» дубликат и
                    # проверка ниже перестаёт срабатывать.
                    if not getattr(self, "identity_fault", False):
                        self.frames[module] = (frame, time.time())
                    if self.port is None:
                        self.port = link.path
                    memory_fault_started = (frame.get("fullZeroFault") is True and
                                            (not old_frame or old_frame[0].get("fullZeroFault") is not True))
            if fault:
                if not self.identity_fault:
                    fault += "; исправьте и перезапустите программу"
                self._begin_discovery_stop_locked(fault, latch=True)
            elif memory_fault_started:
                # Revoke queued steering/traction and retain a chassis-wide
                # latch even if this faulty wheel later disappears from USB.
                self._full_zero_fault_latched = True
                self._full_zero_fault_epoch += 1
                memory_fault_epoch = self._full_zero_fault_epoch
                self._full_zero_inhibit = True
                self.brake_for_keyboard()
            elif fresh_module and self._full_zero_inhibit:
                # A board can be identified after the fault/STOP was first
                # observed. Stop its steering too before its writer starts.
                try:
                    link.commands.put_nowait(b"s q\nb\n")
                except queue.Full:
                    self._brake_all(stop_steering=True)
        if fault:
            self._discovery_stop(fault, latch=True, begun=True)
            return True
        if memory_fault_started:
            # STOP and the in-memory gate are already set. Persist outside the
            # serial-reader thread: during first identification the wheel's
            # writer may not have started yet, and fsync must not delay STOP.
            try:
                threading.Thread(target=self._persist_detected_full_zero_fault,
                                 args=(memory_fault_epoch,), daemon=True).start()
            except RuntimeError:
                self._note_status("error", "Не удалось запустить запись журнала ошибки памяти; "
                                  "блокировка пока только в памяти процесса")
        self._refresh_auto_readiness()
        if fresh_module:
            self._note_status("ok", "автопоиск: %s · колесо %s · fw%d" % (link.path, module, frame["firmware"]))
        return True

    @staticmethod
    def _read_link_chunk(dev):
        # readline() calls pyserial.read(1) for every byte. Drain the currently
        # available chunk instead; if idle, block for the first byte only.
        return dev.read(max(1, min(1024, dev.in_waiting)))

    def _link_bytes(self, link, raw):
        """UART timeouts may split a line; only a newline completes a frame.

        Bound memory on binary/noisy ports and discard the *whole* oversized
        line, rather than interpreting a valid-looking suffix as telemetry.
        """
        telemetry = False
        for byte in raw:
            if byte == 10:
                if not link.rx_discard and link.rx:
                    telemetry = self._link_line(
                        link, link.rx.decode("utf-8", "replace")) or telemetry
                link.rx.clear()
                link.rx_discard = False
            elif not link.rx_discard:
                link.rx.append(byte)
                if len(link.rx) > self.MAX_LINE_BYTES:
                    link.rx.clear()
                    link.rx_discard = True
        return telemetry

    # ------------------------------------------------------------ потоки портов #
    def _candidate_ports(self):
        """Enumerate USB serial devices; opening and probing happen under locks."""
        if self.auto_discovery:
            try:
                ports = list(self.port_provider() if self.port_provider else [])
                blocked = set(self.blocked_ports() if self.blocked_ports else ())
                blocked |= {os.path.realpath(p) for p in blocked}
            except Exception as exc:  # discovery must fail closed
                self.last_error = "Не удалось перечислить USB: %s" % exc
                self._discovery_stop(self.last_error, latch=True)
                return []
        else:
            ports = list(self.module_ports.values())
            blocked = set()
        with self.lock:
            known_unknown = dict(self._unknown_devices) if self.auto_discovery else {}
            known_peripherals = dict(self._bms_results) if self.auto_discovery else {}
        out, excluded, seen, excluded_real = [], [], set(), set()
        for path in ports:
            path = str(path or "").strip()
            if not path or not os.path.exists(path):
                continue
            real = os.path.realpath(path)
            if real in seen:
                continue
            # A positively classified BMS/lidar stays in the topology when
            # its owner takes the lock; otherwise the two owners can reset it
            # repeatedly. An unclassified/silent port must NOT bypass a newly
            # added operator exclusion and get passively opened again.
            blocked_now = path in blocked or real in blocked
            fingerprint = self._device_fingerprint(path) if blocked_now else None
            result = known_peripherals.get(real)
            classified = (fingerprint is not None and known_unknown.get(real) == fingerprint and
                          result is not None and result[0] == fingerprint)
            if blocked_now and not classified:
                if real not in excluded_real:
                    excluded.append(path)
                    excluded_real.add(real)
                continue
            seen.add(real)
            out.append(path)
        reason = "USB-состав изменился: останавливаю и проверяю устройства"
        stop = False
        with getattr(self, "_commands_lock", nullcontext()):
            with self.lock:
                if self.auto_discovery:
                    topology = {(os.path.realpath(p), self._device_fingerprint(p)) for p in out}
                    old = getattr(self, "_usb_topology", None)
                    changed = old is not None and old != topology
                    self._usb_topology = topology
                    self._unknown_devices = {real: fingerprint for real, fingerprint in self._unknown_devices.items()
                                             if (real, fingerprint) in topology}
                    self._bms_results = {real: result for real, result in self._bms_results.items()
                                         if (real, result[0]) in topology}
                else:
                    changed = False
                self.candidates = list(out)
                self.excluded_candidates = list(excluded)
            if changed and self.serial_ready.is_set():
                self._begin_discovery_stop_locked(reason)
                stop = True
        if stop:
            self._discovery_stop(reason, begun=True)
        if changed:
            self._publish_auto_discovery()
        return out

    def _lidar_needs(self, port):
        """Порт сейчас нужен лидару (он ищет свой или уже читает этот)."""
        guard = getattr(self, "yield_to_lidar", None)
        if guard is None:
            return False
        try:
            return bool(guard(port))
        except Exception:                 # noqa: BLE001 — лидар не ломает колёса
            return False

    def _claim(self, port):
        """Занять межпроцессный замок порта.

        Возвращает владение, ``None`` (порт занят лидаром или вторым процессом
        робота) или :data:`_UNCLAIMED`, если замков нет вовсе.
        """
        claim = getattr(self, "claim", None)
        if claim is None:
            return _UNCLAIMED
        try:
            return claim(port)
        except Exception:                 # noqa: BLE001 — без замка живём как раньше
            return _UNCLAIMED

    def _unclaim(self, token):
        if token is _UNCLAIMED or token is None:
            return
        release = getattr(self, "release", None)
        if release is None:
            return
        try:
            release(token)
        except Exception:                 # noqa: BLE001 — замок уже не наш
            pass

    def _tag(self, port, on=True):
        callback = getattr(self, "tag_module" if on else "untag_module", None)
        if callback is None:
            return
        try:
            callback(port)
        except Exception:                 # noqa: BLE001 — отметка не критична
            pass

    def _open_new_links(self):
        """Открыть порты, которых ещё нет в работе: каждый — своё колесо."""
        candidates = self._candidate_ports()
        now = time.monotonic()
        if not candidates and not self.links:
            self.serial_ready.clear()
            self._note_status("warn", "колёса: USB-устройства не найдены")
            return
        waiting_for_lidar = False
        for candidate in candidates:
            with self.lock:
                # Candidate aliases can change between rescans. Opening the
                # same tty again can toggle DTR and reset an Arduino even when
                # the subsequent pyserial exclusive lock fails.
                device = os.path.realpath(candidate)
                busy = {link.device for link in self.links.values()}
                busy.update(os.path.realpath(p) for p in self._spawning)
                busy.update(getattr(self, "_manual_lidar_probes", set()))
                if device in busy:
                    continue
                fingerprint = self._device_fingerprint(candidate)
                known_unknown = (self.auto_discovery and fingerprint is not None and
                                 self._unknown_devices.get(device) == fingerprint)
                classified = (fingerprint is not None and
                              self._bms_results.get(device, (None,))[0] == fingerprint)
                if known_unknown:
                    checked_at = self._unknown_checked_at.get(device, 0)
                    if classified or now - checked_at < 10.0:
                        continue
                    # Retry silent/unknown peripherals passively; no writes.
                    self._unknown_devices.pop(device, None)
                if self._cooldown.get(candidate, 0.0) > now:
                    continue
            if self._lidar_needs(candidate):
                # Лидар ищет свой порт (или уже читает этот): колёса ждут, иначе
                # его перебор упирается в порты, которые держим мы.
                waiting_for_lidar = True
                continue
            with self.lock:
                if (candidate in self.links or candidate in self._spawning or
                        os.path.realpath(candidate) in getattr(self, "_manual_lidar_probes", set())):
                    continue
                self._spawning.add(candidate)
            link = _WheelLink(candidate)
            threading.Thread(target=self._link_worker, args=(link,), daemon=True).start()
        if waiting_for_lidar and not self._spawning and not self.links:
            self._note_status("warn", "колёса: лидар использует порт — жду")
        self._refresh_auto_readiness()

    def _manual_link_still_assigned(self, link):
        if not self.auto_discovery or not getattr(self, "manual_ports", False):
            return True
        with self.lock:
            return link.device in {os.path.realpath(p) for p in self.candidates}

    def _link_worker(self, link):
        """Passively identify a wheel before starting its command writer."""
        serial = self._serial
        dev = None
        writer = None
        failure = None
        token = self._claim(link.path)
        identified = False
        fingerprint = self._device_fingerprint(link.path)
        try:
            if token is None or (self.auto_discovery and (token is _UNCLAIMED or token == -1)):
                # Automatic probing is forbidden without the shared lock: even
                # a failed open could toggle DTR on somebody else's device.
                if token is None:
                    self.last_error = "USB-порт %s занят другим процессом (общий замок)" % link.path
                else:
                    self.last_error = "Недоступен общий замок USB-порта %s" % link.path
                self._note_status("warn", self.last_error)
                with self.lock:
                    self._cooldown[link.path] = time.monotonic() + self.RETRY_S
                return
            if self.auto_discovery and (fingerprint is None or os.path.realpath(link.path) != link.device):
                raise OSError("USB-порт изменился до открытия")
            # exclusive: второй процесс не может открыть тот же UART и читать
            # его вперемешку (строки телеметрии рвутся, команды теряются).
            # Bound a stalled write so that a broken USB device cannot leave
            # its writer blocked forever; firmware watchdog remains active.
            dev = serial.Serial(link.path, self.baud, timeout=0.2, write_timeout=0.2, exclusive=True)
            if self.auto_discovery:
                opened = os.fstat(dev.fileno())
                if (fingerprint != (opened.st_dev, opened.st_ino, opened.st_rdev, opened.st_ctime_ns) or
                        fingerprint != self._device_fingerprint(link.path) or
                        os.path.realpath(link.path) != link.device):
                    raise OSError("USB-порт изменился во время открытия")
                link.fingerprint = fingerprint
            link.serial = dev
            with self.lock:
                self.links[link.path] = link
            # No bytes are written to a candidate until its identity is
            # validated; opening a serial adapter may nevertheless toggle DTR.
            deadline = time.monotonic() + self.PROBE_S
            # Ждём, пока порт не будет опознан: либо как legacy-колесо, либо
            # получив @F/@TLM от fw22- (module), либо от fw30+ (modules).
            while not self._stop and not link.legacy_wheel and time.monotonic() < deadline:
                # Дубликат роли опознан сразу: ждать PROBE_S незачем, порт
                # всё равно закроется после STOP.
                if link.module or link.modules or link in getattr(self, "_duplicate_links", ()):
                    break
                raw = self._read_link_chunk(dev)
                if not self._manual_link_still_assigned(link):
                    raise OSError("назначение USB-порта колёс снято или изменено")
                if raw:
                    self._link_bytes(link, raw)
            if (link.module is None and not link.modules and not link.legacy_wheel
                    and link not in getattr(self, "_duplicate_links", ())):
                detected_lidar = False
                if self.auto_discovery and self.passive_lidar_probe is not None and not self._stop:
                    try:
                        # No commands to unidentified peripherals. A silent or
                        # unrecognised device must remain unclassified.
                        detected_lidar = bool(self.passive_lidar_probe(dev, lambda: self._stop))
                    except Exception as exc:  # noqa: BLE001 — unknown is not safe
                        self._note_status("warn", "пассивная проверка лидара %s: %s" % (link.path, exc))
                if self.auto_discovery and fingerprint is not None and fingerprint == self._device_fingerprint(link.path):
                    with self.lock:
                        self._unknown_devices[link.device] = fingerprint
                        self._unknown_checked_at[link.device] = time.monotonic()
                        if detected_lidar:
                            self._bms_results[link.device] = (fingerprint, False)
                elif not self.auto_discovery:
                    self._note_status("warn", "порт %s: нет телеметрии колеса" % link.path)
                return
            identified = True
            # A legacy wheel is held and tagged to protect it from other USB
            # probes, but has no usable position and never gets a writer.
            if (link.module is not None or link.modules
                    or link in getattr(self, "_duplicate_links", ())):
                writer = threading.Thread(target=self._link_writer, args=(link, dev), daemon=True)
                writer.start()
            # Отметка «здесь колесо»: лидар такой порт не перебирает — его
            # открытие сбрасывает плату и рвёт телеметрию.
            self._tag(link.path)
            # Keep the shared real-device lock until close. pyserial's tty
            # lock alone cannot prevent another subsystem opening/resetting
            # the board before it attempts its own exclusive lock.
            last_telemetry = time.monotonic()
            next_tag = last_telemetry + self.TAG_REFRESH_S
            while not self._stop:
                raw = self._read_link_chunk(dev)
                if not self._manual_link_still_assigned(link):
                    raise OSError("назначение USB-порта колёс снято или изменено")
                if (self.auto_discovery and
                        (os.path.realpath(link.path) != link.device or
                         self._device_fingerprint(link.path) != link.fingerprint)):
                    raise OSError("USB-устройство изменилось")
                if link.writer_error is not None:
                    raise OSError("ошибка записи USB: %s" % link.writer_error)
                if raw and self._link_bytes(link, raw):
                    last_telemetry = time.monotonic()
                if time.monotonic() - last_telemetry >= self.TELEMETRY_TIMEOUT_S:
                    raise TimeoutError(
                        "нет телеметрии @TLM %.0f с; переподключаю USB — проверьте питание разветвителя, кабель и прошивку"
                        % self.TELEMETRY_TIMEOUT_S)
                if time.monotonic() >= next_tag:
                    self._tag(link.path)
                    next_tag = time.monotonic() + self.TAG_REFRESH_S
        except Exception as exc:          # noqa: BLE001 — порт может пропасть
            failure = exc
            self.last_error = "%s: %s%s" % (link.path, exc, self._port_error_hint(exc))
        finally:
            link.writer_stop.set()
            if dev is not None:
                try:
                    dev.cancel_write()
                except Exception:         # noqa: BLE001 — уже закрыт или не поддерживается
                    pass
                try:
                    dev.close()
                except Exception:         # noqa: BLE001 — порт уже мёртв
                    pass
            lost_modules = set()
            stop_begun = False
            with self._commands_lock:
                with self.lock:
                    self.links.pop(link.path, None)
                    self._spawning.discard(link.path)
                    self._cooldown[link.path] = time.monotonic() + self.RETRY_S
                    # Удаляем ВСЕ колёса, сидевшие на этом порту (на fw30+ их 2).
                    lost_modules = set()
                    if link.module and self.modules.get(link.module) == link.path:
                        lost_modules.add(link.module)
                    for m in (link.modules or set()):
                        if self.modules.get(m) == link.path:
                            lost_modules.add(m)
                    for m in lost_modules:
                        self.modules.pop(m, None)
                        self.frames.pop(m, None)
                    if not self.modules:
                        self.serial_ready.clear()
                        self.port = None
                lost_label = ", ".join(sorted(lost_modules))
                if lost_modules and not self._stop and self.auto_discovery:
                    self._begin_discovery_stop_locked("колёса %s: связь потеряна" % lost_label)
                    stop_begun = True
            if stop_begun:
                # A dual link loses two wheels at once; both must invalidate
                # routing and stop the remaining board just like a single loss.
                self._discovery_stop("колёса %s: связь потеряна" % lost_label, begun=True)
            elif lost_modules and not self._stop and not self.auto_discovery:
                self._cancel_maneuver("module_offline")
                if any([self._brake_for_lost_module(module) for module in lost_modules]):
                    self._brake_all()
            if writer is not None:
                writer.join(timeout=0.5)
            self._unclaim(token)
            if failure is not None and not self._stop:
                self._note_status(
                    "warn",
                    "колесо %s (%s): %s%s — жду переподключения"
                    % (link.module or "не опознано", link.path, failure, self._port_error_hint(failure)))
            if identified and not self._stop:
                # Порт потерян: снимаем отметку, иначе лидар считал бы его чужим,
                # даже если на место колеса воткнули лидар.
                self._tag(link.path, on=False)
            if lost_modules and not self._stop:
                self._note_status("warn", "колёса %s: порт %s пропал" % (lost_label, link.path))
            self._refresh_auto_readiness()

    def _reader(self):
        try:
            import serial                # pyserial, только для реального железа
        except ImportError:
            print("! master: pyserial не установлен (pip install pyserial) — порты колёс выключены")
            self._note_status("error", "мастер: pyserial не установлен — порты колёс выключены")
            return
        self._serial = serial
        next_scan = next_maneuver = next_publish = 0.0
        while not self._stop:
            # Clear BEFORE draining: a concurrent put after the drain remains
            # visible to wait(), so no command can miss its wakeup.
            self._dispatch_wakeup.clear()
            now = time.monotonic()
            if now >= next_scan:
                next_scan = now + (self.AUTO_RESCAN_S if self.auto_discovery else self.RESCAN_S)
                if not self._hold_ports:      # прошивка: USB занят avrdude
                    self._open_new_links()
            if self.auto_discovery and now >= next_publish:
                next_publish = now + 1.0
                self._publish_auto_discovery()
            self._fanout_commands()
            now = time.monotonic()
            if now >= next_maneuver:
                self._maneuver_tick()
                # Keep the maneuver's 50 ms cadence: extra command wakeups must
                # not speed up its ramp or change its odometry integration.
                next_maneuver = time.monotonic() + 0.05
            now = time.monotonic()
            if self.links or self._spawning:
                delay = max(0.0, min(next_maneuver, next_scan) - now)
            else:
                delay = max(0.0, min(self.RETRY_S, next_scan - now))
            self._dispatch_wakeup.wait(delay)

    # -------------------------------------------------------------- телеметрия #
    def read(self, now=None):
        now = time.time() if now is None else now
        with self.lock:
            frames = dict(self.frames)
            modules = dict(getattr(self, "modules", None) or {})
            links = {}
            for path, item in (getattr(self, "links", None) or {}).items():
                serial_port = getattr(item, "serial", None)
                links[path] = (getattr(item, "device", None), getattr(item, "fingerprint", None),
                               getattr(item, "module", None),
                               bool(serial_port and getattr(serial_port, "is_open", False)),
                               bool(getattr(item, "legacy_wheel", False)))
            fault = getattr(self, "identity_fault", "")
            port = getattr(self, "port", None)
            candidate_list = getattr(self, "candidates", None)
            if candidate_list is None:  # older/test sources may not have scanned yet
                candidate_list = getattr(self, "ports", None) or ([port] if port else [])
            candidates = list(candidate_list)
            excluded = list(getattr(self, "excluded_candidates", None) or [])
            unknown = dict(getattr(self, "_unknown_devices", None) or {})
            peripheral = dict(getattr(self, "_bms_results", None) or {})
            ready_event = getattr(self, "serial_ready", None)
            ready = bool(ready_event and ready_event.is_set())
            auto = bool(getattr(self, "auto_discovery", False))

        # Show a role's port only while the same open device still has a fresh
        # CRC-validated frame. A changed symlink, stale frame or duplicate ID
        # must not turn a former path into a falsely assigned wheel on screen.
        confirmed = {}
        if auto and not fault:
            for mid, path in modules.items():
                entry = frames.get(mid)
                item = links.get(path)
                if (entry is not None and now - entry[1] < self.STALE_S and
                        (entry[0].get("firmware") or 0) >= 22 and item is not None and
                        item[2] == mid and item[3] and item[1] is not None and
                        os.path.realpath(path) == item[0] and self._device_fingerprint(path) == item[1]):
                    confirmed[mid] = {"port": item[0], "portPath": path}

        motors = []
        link = False
        for mid in MODULE_NAMES.values():
            entry = frames.get(mid)
            fresh = entry is not None and (now - entry[1]) < self.STALE_S
            if fresh:
                link = True
                frame = entry[0]
                error = frame.get("calibError")
                # Keep angle/deg as the step estimate used by the control stack.
                # Измерение с датчика обратной связи (энкодер KY-040 вместо
                # энкодера). Если показание невалидно — UI показывает угол
                # по шагам и обязан это явно подписать.
                enc_angle = frame.get("encAngle")
                if (not frame.get("enc") or frame.get("encMode") is not True or not frame.get("cal")
                        or frame.get("calib") or frame.get("fullZeroFault") is not False
                        or not isinstance(enc_angle, (int, float))
                        or isinstance(enc_angle, bool) or not math.isfinite(enc_angle)
                        or abs(enc_angle) > 180):
                    enc_angle = None
                step_angle = round(frame["deg"], 2)
                motors.append({"id": mid, "title": MODULE_TITLES[mid],
                               "angle": step_angle,
                               "encAngle": round(enc_angle, 2) if enc_angle is not None else None,
                               "potAngle": round(enc_angle, 2) if enc_angle is not None else None,
                               "displayAngle": round(enc_angle, 2) if enc_angle is not None else step_angle,
                               "angleSource": "enc" if enc_angle is not None else "steps",
                               "targetAngle": round(frame["tgt"], 2),
                               "rpm": frame.get("rpm"), "temp": None,
                               "drivePercent": frame.get("drivePercent"),
                               "homed": frame["cal"], "manualZero": frame.get("manualZero", frame["cal"]),
                               "homeSource": frame.get("home") or ("manual" if frame["cal"] else "none"),
                               "opto": frame.get("opto"), "calibError": error or 0,
                               "calibErrorText": CALIB_ERRORS.get(error) if error else None,
                               "firmware": frame.get("firmware"),
                               "fullZeroFault": frame.get("fullZeroFault"),
                               "enc": frame.get("enc", False),
                               "encMode": frame.get("encMode"),
                               "encHold": frame.get("encHold"),
                               "pot": frame.get("enc", False),
                               "potMode": frame.get("encMode"),
                               "potHold": frame.get("encHold"),
                               "tach": frame.get("tach"),
                               "driveMaxPercent": frame.get("driveMaxPercent"),
                               "driveDutyPermille": frame.get("driveDutyPermille"),
                               "driveServoValue": frame.get("driveServoValue"),
                               "tachHz": frame.get("tachHz"),
                               "scRpm": frame.get("scRpm"), "scHz": frame.get("scHz"),
                               "scPpr": frame.get("scPpr"), "scCount": frame.get("scCount"),
                               "scRecent": frame.get("scRecent"),
                               "brakeId": frame.get("brakeId"), "neutralId": frame.get("neutralId"),
                               "neutralLocked": frame.get("neutralLocked"),
                               "liveId": frame.get("liveId"), "liveSeq": frame.get("liveSeq"),
                               "telemetryAgeS": round(max(0.0, now - entry[1]), 3),
                               "online": True, "fault": None,
                               "moving": frame["moving"], "calibrating": frame["calib"],
                               "cycling": frame.get("cycle", False)})
            else:
                motors.append({"id": mid, "title": MODULE_TITLES[mid], "angle": None,
                               "encAngle": None, "potAngle": None,
                               "displayAngle": None, "angleSource": None,
                               "targetAngle": None, "rpm": None, "temp": None,
                               "drivePercent": None, "homed": None, "online": False, "fault": None,
                               "enc": None, "encMode": None, "encHold": None,
                               "pot": None, "potMode": None, "potHold": None,
                               "tach": None, "driveMaxPercent": None,
                               "driveDutyPermille": None, "driveServoValue": None, "tachHz": None,
                               "scRpm": None, "scHz": None, "scPpr": None, "scCount": None, "scRecent": None,
                               "brakeId": None, "neutralId": None, "neutralLocked": None,
                               "liveId": None, "liveSeq": None,
                               "telemetryAgeS": None, "moving": False, "calibrating": False})
            info = confirmed.get(mid) or {}
            motors[-1].update({"port": info.get("port"), "portPath": info.get("portPath")})
        out = NoSource().read()              # АКБ и маршрут пока не передаются
        out["motors"] = motors
        out["drive"] = self.drive_status(now)
        # Это скорость окружности колёс, а не скорость корпуса: при развороте
        # на месте, вывешенных колёсах и проскальзывании они различаются. Не
        # подменяем speedMps, которую другие подсистемы считают скоростью робота.
        config = self.maneuver_config()
        diameter = (config.get("chassis") or {}).get("wheelDiameterMm", 215.9)
        sc_values = [(m.get("scRpm"), m.get("scPpr")) for m in motors if m.get("online")]
        if len(sc_values) == 4 and all(isinstance(rpm, (int, float)) and
                                       isinstance(ppr, int) and ppr > 0 and
                                       0 <= rpm <= 404000.0 / ppr + 0.1
                                       for rpm, ppr in sc_values):
            out["wheelSpeedMps"] = round(sum(rpm for rpm, _ in sc_values) / 4.0 *
                                         math.pi * float(diameter) / 60000.0, 3)
        else:
            out["wheelSpeedMps"] = None
        # Пресеты манёвров — статичная настройка, но экран рисует форму из неё.
        out["maneuverConfig"] = config
        out["mode"] = "МАСТЕР НА СВЯЗИ" if link else None
        out["linkOk"] = link
        out["masterMessages"] = self.recent_messages(8) if hasattr(self, "messages") else []
        # These are diagnostics, not permission to access a candidate. A
        # passively checked but unclassified USB device still blocks commands.
        unclassified = []
        if auto:
            identified_devices = {info["port"] for info in confirmed.values()}
            for path in candidates:
                real = os.path.realpath(path)
                fingerprint = self._device_fingerprint(path)
                result = peripheral.get(real)
                classified = (fingerprint is not None and unknown.get(real) == fingerprint and
                              result is not None and result[0] == fingerprint)
                if real not in identified_devices and not classified:
                    unclassified.append(path)
        verified_paths = {mid: info["portPath"] for mid, info in confirmed.items()}
        out["masterPort"] = {
            "configured": getattr(self, "configured_port", port),
            "active": (next(iter(verified_paths.values()), None) if auto and ready
                       else port if not auto and ready else None),
            "candidates": candidates,
            "excluded": excluded,
            "unclassified": unclassified,
            "error": fault or (getattr(self, "last_error", "") if not ready else "") or None,
            "auto": auto,
            "manual": bool(getattr(self, "manual_ports", False)),
            "ready": ready,
            "legacy": [path for path, item in links.items() if item[4]],
            "modules": verified_paths if auto else modules,
            "open": list(links),
        }
        return out

class MasterPeerSource:
    """Пульт (8080) без собственного UART: телеметрия берётся с бортового экрана.

    Порт мастера один, и владеет им бортовой экран (8090). Если открыть его ещё
    раз из пульта, два процесса читают одни и те же байты, строки рвутся, а
    команды отбрасываются. Этот источник только опрашивает телеметрию.
    Веб-вкладка /controls посылает команды через отдельный авторизованный
    HTTP-прокси /api/control/* на борт, не вызывая методы этого источника.
    """

    name = "master-peer"
    supports_individual_steer = False
    supports_drive = False
    POLL_S = 0.2
    STALE_S = 1.5

    def __init__(self, peer_url, fetch=None):
        self.peer_url = peer_url
        self.lock = threading.Lock()
        self.snapshot_data = None
        self.snapshot_time = 0.0
        self.error = "ещё не опрошен"
        self._fetch = fetch or self._http_get
        threading.Thread(target=self._poll, daemon=True).start()

    def _http_get(self):
        import urllib.request
        with urllib.request.urlopen(self.peer_url, timeout=1.0) as response:
            return json.loads(response.read().decode("utf-8", "replace"))

    def _poll(self):
        while True:
            try:
                body = self._fetch()
                data = body.get("data") if isinstance(body, dict) else None
                if not isinstance(data, dict):
                    raise ValueError("экран не вернул телеметрию")
                with self.lock:
                    self.snapshot_data = data
                    self.snapshot_time = time.time()
                    self.error = ""
            except Exception as exc:  # noqa: BLE001 — экран может быть выключен
                with self.lock:
                    self.error = str(exc) or type(exc).__name__
            time.sleep(self.POLL_S)

    def read(self, now=None):
        now = time.time() if now is None else now
        with self.lock:
            data = self.snapshot_data
            fresh = data is not None and now - self.snapshot_time < self.STALE_S
            error = self.error
        out = NoSource().read()
        if not fresh:
            # Не выдаём потерю связи за гарантированно снятый E-STOP: UI
            # должен консервативно считать состояние борта неизвестным/запертым.
            out["estop"] = {"unknown": True}
            out["peer"] = {"url": self.peer_url, "error": error or "нет связи с бортовым экраном"}
            return out
        out["motors"] = data.get("motors") or out["motors"]
        out["cameras"] = data.get("cameras") if isinstance(data.get("cameras"), list) else []
        out["drive"] = data.get("drive") or out["drive"]
        out["masterMessages"] = data.get("masterMessages") or []
        out["masterPort"] = data.get("masterPort")
        out["linkOk"] = bool(data.get("linkOk"))
        out["mode"] = data.get("mode")
        out["estop"] = data.get("estop")
        out["peer"] = {"url": self.peer_url, "error": ""}
        return out

    def steer_module(self, module, angle, now=None):
        return {"ok": False, "reason": "control_not_supported"}

    def zero_module(self, module, now=None):
        return {"ok": False, "reason": "control_not_supported"}

    def calibrate_module(self, module, now=None):
        return {"ok": False, "reason": "control_not_supported"}

    def drive(self, percent, now=None):
        return {"ok": False, "reason": "control_not_supported"}

    def stop_drive(self, now=None):
        return {"ok": False, "reason": "control_not_supported"}


class SerialSource:
    """Реальные модули: 4 UART, кадры телеметрии 16 Б (20 Гц).

    Порт открывается только на время проверки: если за ``PROBE_WINDOW_S`` от
    него не пришло ни одного корректного кадра телеметрии, порт освобождается и
    следующая попытка откладывается (2 → 4 → … → 30 с). Без этого источник
    данных шасси в режиме ``auto`` находил все ``/dev/ttyUSB*`` и держал их
    открытыми навсегда — включая порт USB-лидара, из которого он вычитывал
    байты: лидар в веб-интерфейсе «не отвечал», хотя ``scripts/lidar_check.py``
    (его запускают при остановленном пульте) работал.

    Замок порта (``claim``/``release``): пока порт не доказал, что он — модуль
    шасси, его читает только один процесс робота. ``claim(port)`` возвращает
    признак владения или ``None``, если порт занят лидаром (тот берёт порт
    монопольно, ``exclusive`` в pyserial) либо вторым процессом робота;
    ``release`` снимает замок. Без этого пульт (8080) и бортовой экран (8090)
    читали один и тот же USB-порт вдвоём: байты доставались тому, кто успел, а
    второй получал от pyserial «device reports readiness to read but returned no
    data (… multiple access on port?)». Лидару же порт не доставался вовсе: его
    перебор упирался в «занят», хотя порт держало это же приложение, — и на
    экране появлялся совет «проверь питание и кабель лидара».

    Как только на порту подтвердилась телеметрия, замок снимается, а порт
    читается дальше как раньше — в том числе вторым процессом робота: оба экрана
    обязаны показывать одни и те же модули. Для лидара такой порт — просто «нет
    данных»: он переберёт его вместе с остальными USB и отпустит, поделив эти
    секунды с экранами.

    Из замка видно только «занят / свободен», а на роботе с двумя адаптерами
    этого мало: пока лидар искал свой порт, модули успевали взять оба под свою
    проверку, и лидар писал «все 2 порт(ов) заняты другой программой» — то есть
    винил чужую программу там, где порты держало это же приложение. Поэтому есть
    два необязательных механизма (приходят из ``robot_control.lidar`` через
    ``robot_control/slam.py``; в отдельном запуске ``backend.py`` их нет и
    поведение прежнее):

      * ``yield_to_lidar(port)`` — «лидар ещё ищет порт (или читает этот), не
        занимай его сейчас»: поток ждёт и не открывает порт, пока лидар не нашёл
        свой. Порт, уже подтверждённый кадрами телеметрии, не уступается никогда:
        иначе телеметрия пропадала бы с обоих экранов на каждом круге поиска
        лидара (``PROBE_WINDOW_S``);
      * ``tag_module(port)`` / ``untag_module(port)`` — отметка в ``data/``, что
        на порту подтвердились модули шасси. Лидар такие порты не перебирает.
        Отметка снимается, как только окно проверки кончилось без кадров: если
        адаптер модулей выдернули и на его место воткнули лидар, порт не остаётся
        «занятым» навсегда.
    """

    name = "serial"

    #: Сколько секунд ждём кадр телеметрии, прежде чем освободить порт.
    PROBE_WINDOW_S = 2.0
    #: Пауза между попытками на «чужом» порту: растёт, чтобы не дёргать его.
    BACKOFF_START_S = 2.0
    BACKOFF_MAX_S = 30.0
    #: Как часто обновляем отметку «здесь модули шасси», пока идут кадры: чаще
    #: незачем (отметку читает лидар), реже — рискуем, что она протухнет.
    TAG_REFRESH_S = 5.0
    #: Пауза, пока лидар ищет свой порт: короткая, чтобы модули вернулись к
    #: своим портам сразу, как только поиск кончился (или окно приоритета истекло).
    YIELD_SLEEP_S = 0.5

    def __init__(self, ports, baud=115200, claim=None, release=None,
                 yield_to_lidar=None, tag_module=None, untag_module=None):
        self.ports = ports
        self.baud = baud
        #: Межпроцессный замок порта (см. docstring класса): ``claim(port)`` →
        #: владение или ``None``, ``release(владение)`` — снять. ``None`` —
        #: замков нет (отдельный запуск ``slam_gui/backend.py`` без пульта).
        self.claim = claim
        self.release = release or (lambda token: None)
        #: ``yield_to_lidar(port)`` → True, если порт сейчас нужен лидару.
        self.yield_to_lidar = yield_to_lidar
        #: Отметка порта, на котором подтвердилась телеметрия модулей.
        self.tag_module = tag_module
        self.untag_module = untag_module
        self.lock = threading.Lock()
        self.frames = {}                 # id модуля → последний кадр
        self.cargo = {"kg": 80, "closed": True}
        self.seen = 0.0
        self._stop = False
        for idx, port in enumerate(ports):
            threading.Thread(target=self._reader, args=(port, idx + 1), daemon=True).start()

    def _reader(self, port, default_id):
        try:
            import serial                    # pyserial, только для реального железа
        except ImportError:
            print("! serial: pyserial не установлен (pip install pyserial) — модуль %s выключен" % port)
            return
        buf = b""
        backoff = self.BACKOFF_START_S
        reported_busy = False
        reported_yield = False
        announced = False
        tagged_at = 0.0
        last_frame = 0.0                 # когда на этом порту видели кадр телеметрии
        while not self._stop:
            confirmed = False
            token = None
            if self.yield_to_lidar is not None and self.yield_to_lidar(port):
                # Лидар ещё ищет свой порт (см. docstring): подождём, не занимая
                # порты своей проверкой. Иначе его перебор упирается в «занят», и
                # он перестаёт видеть лидар, хотя порты держит это же приложение.
                if not reported_yield:
                    reported_yield = True
                    print("· serial %s: лидар ищет свой порт — жду" % port)
                time.sleep(self.YIELD_SLEEP_S)
                continue
            reported_yield = False
            if self.claim is not None:
                token = self.claim(port)
                if token is None:
                    # Порт занят: его держит лидар (в том числе пока ищет свой
                    # порт) или второй процесс робота. Ждём молча — не забиваем
                    # журнал повторами и не отбираем у лидара байты.
                    if not reported_busy:
                        reported_busy = True
                        self._note_busy(port, backoff)
                    time.sleep(backoff)
                    backoff = min(backoff * 2, self.BACKOFF_MAX_S)
                    continue
            try:
                with serial.Serial(port, self.baud, timeout=0.2) as dev:
                    if not announced:
                        # «открыт» печатаем один раз на порт, а не на каждом круге
                        # перебора: иначе журнал пульта целиком состоит из этих
                        # строк и по нему не видно, что вообще происходит.
                        announced = True
                        print("· serial: %s открыт (модуль %d)" % (port, default_id))
                    reported_busy = False
                    deadline = time.monotonic() + self.PROBE_WINDOW_S
                    while not self._stop:
                        chunk = dev.read(64)
                        if chunk:
                            buf += chunk
                            while True:
                                frame, buf = pick_telemetry(buf)
                                if not frame:
                                    break
                                confirmed = True
                                mid = frame.get("moduleId") or default_id
                                with self.lock:
                                    self.frames[mid] = frame
                                    self.seen = time.time()
                                last_frame = time.time()
                                if (self.tag_module is not None
                                        and time.monotonic() - tagged_at >= self.TAG_REFRESH_S):
                                    # Отметка «здесь модули шасси»: лидар такие порты
                                    # не перебирает (см. docstring класса).
                                    tagged_at = time.monotonic()
                                    self.tag_module(port)
                        if confirmed:
                            if time.time() - last_frame > self.PROBE_WINDOW_S:
                                # Кадры кончились: держать порт открытым «на всякий
                                # случай» нельзя — модули могли выдернуть, а на их
                                # место встать лидар; отметка «здесь модули» уйдёт
                                # вслед за окном проверки (см. ниже).
                                break
                            # Модуль говорит протоколом шасси — порт наш, держим
                            # его открытым. Замок при этом снимаем: второй процесс
                            # робота должен читать модули как раньше (см. docstring).
                            if token is not None:
                                self.release(token)
                                token = None
                            backoff = self.BACKOFF_START_S
                            deadline = time.monotonic() + self.PROBE_WINDOW_S
                            continue
                        if time.monotonic() >= deadline:
                            break
            except Exception as exc:          # noqa: BLE001 — порт может пропасть
                text = str(exc).lower()
                if "busy" in text or "resource" in text:
                    # Порт занят: его читает лидар (``exclusive``) или второй
                    # процесс робота. Молча ждём — не забиваем журнал повторами.
                    if not reported_busy:
                        reported_busy = True
                        self._note_busy(port, backoff)
                else:
                    print("! serial %s: %s — повтор через %d с" % (port, exc, int(backoff)))
            finally:
                if token is not None:
                    # Порт не подтвердился как модуль шасси — отпускаем его:
                    # следующая попытка позже, а лидар успеет забрать его себе.
                    self.release(token)
                    token = None
            if self.untag_module is not None and (
                    not confirmed or time.time() - last_frame > self.PROBE_WINDOW_S):
                # За целое окно проверки кадров не было: порт молчит или его
                # забрал лидар. Снимаем отметку «здесь модули шасси», иначе лидар
                # считал бы порт чужим и не открыл бы на нём лидара, если
                # адаптеры поменяли местами (или модули просто выдернули).
                self.untag_module(port)
            if self._stop:
                return
            time.sleep(backoff)
            if not confirmed:
                backoff = min(backoff * 2, self.BACKOFF_MAX_S)

    @staticmethod
    def _note_busy(port, backoff):
        print("· serial %s: порт занят (лидар или второй процесс) — жду %d с"
              % (port, int(backoff)))

    def read(self):
        with self.lock:
            frames = dict(self.frames)
            seen = self.seen
        motors = []
        volts_all, amps_all = [], []
        for num, name in MODULE_NAMES.items():
            f = frames.get(num)
            if not f:
                motors.append({"id": name, "title": MODULE_TITLES[name], "angle": 0.0,
                               "rpm": 0.0, "temp": 0.0, "homed": False, "online": False})
                continue
            rpm = f["encDelta"] * 6 * 60 / 360.0 * 10            # 6 имп/об·10 → об/мин (при 10 Гц опросе)
            motors.append({"id": name, "title": MODULE_TITLES[name], "angle": f["steerDeg"],
                           "rpm": rpm, "temp": 0.0, "homed": f["homed"], "online": True,
                           "fault": f["fault"], "amps": f["amps"], "pwm": f["pwm"]})
            volts_all.append(f["volts"])
            amps_all.append(f["amps"])
        volts = sum(volts_all) / len(volts_all) if volts_all else 0.0
        amps = sum(amps_all) if amps_all else 0.0
        link = (time.time() - seen) < 1.0 if seen else False
        battery = pack_state(volts or PACK["nominalV"], amps)
        return {
            "motors": motors,
            "battery": battery,
            "cargo": dict(self.cargo),
            "mode": "АВТОНОМНЫЙ РЕЖИМ" if link else "НЕТ СВЯЗИ С МОДУЛЯМИ",
            "route": "—",
            "speedMps": round(sum(abs(m.get("rpm", 0)) for m in motors) / 4 * 2 * math.pi * WHEEL_R_M / 60, 2),
            "powerKw": round(battery["watts"] / 1000.0, 2),
            "linkOk": link,
        }


LIDAR_MAX_AGE_S = 1.0     # скан старше — на экран не отдаём (карта пустая)


def scan_points(msg):
    """sensor_msgs/LaserScan -> [{a, r}]: a в радианах из [-pi, pi] (0 — вперёд, против часовой),
    r в метрах. Недостоверные лучи (inf, nan, вне range_min..range_max) пропускаются."""
    points = []
    lo = float(msg.range_min)
    hi = float(msg.range_max)
    inc = float(msg.angle_increment)
    for i, r in enumerate(msg.ranges):
        r = float(r)
        if not math.isfinite(r) or r < lo or r > hi:
            continue
        a = float(msg.angle_min) + i * inc
        a = math.atan2(math.sin(a), math.cos(a))       # в [-pi, pi]
        points.append({"a": round(a, 4), "r": round(r, 3)})
    return points


class RosSource:
    """ROS 2 (rclpy): /modules/state, /battery, /screen/motors и скан лидара.

    Пути к системному ROS 2 добавляются сами (``robot_control/ros_env.py``):
    экран работает из ``.venv`` и без этого не видел ``rclpy`` вовсе. Если ROS 2
    нет — источник не выдумывает данные: ``linkOk`` остаётся ложным, а причина
    видна в ``self.reason``. Демо-симуляции в приложении нет.
    """

    name = "ros"

    def __init__(self):
        self.ok = False
        self.data = {}
        self.scan = []
        self.scan_at = 0.0
        # ROS 2 стоит системно (/opt/ros/<дистрибутив>), а экран запускается из
        # .venv проекта: без подготовки путей rclpy в нём не виден, и источник
        # молча падал в симуляцию (см. robot_control/ros_env.py).
        try:
            from robot_control import ros_env
            ros_env.ensure_python_path()
            # Сигналы приложения (stop.sh, systemd, киоск) не перехватываем:
            # иначе rclpy.init() в фоновом потоке подменяет SIGTERM всего
            # процесса, и экран не может штатно завершиться.
            ros_env.init_rclpy()
            import rclpy                                            # noqa: F401
            from rclpy.node import Node
        except Exception as exc:  # noqa: BLE001 — нет ROS 2, сломан rclpy и т. п.
            print("! ros: rclpy не найден (%s) — источник не подключён." % exc)
            print("       поставь ROS 2 и пакеты лидара: ./scripts/ros2_setup.sh")
            self.fallback = None
            self.reason = "ROS 2 недоступен: rclpy не импортируется в этом интерпретаторе"
            return
        self.fallback = None
        self.reason = ""
        threading.Thread(target=self._spin_node, daemon=True).start()

    def _spin_node(self):
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import Float32, String
        from sensor_msgs.msg import LaserScan
        from rclpy.qos import qos_profile_sensor_data

        source = self
        # Топик скана: по умолчанию /scan, как у драйверов лидаров (RC_LIDAR_ROS_TOPIC).
        scan_topic = os.environ.get("RC_LIDAR_ROS_TOPIC") or "/scan"

        class Bridge(Node):
            def __init__(self):
                super().__init__("rus_slam_screen_bridge")
                self.create_subscription(String, "/screen/state", source._on_state, 10)
                self.create_subscription(Float32, "/battery/voltage", source._on_volts, 10)
                self.create_subscription(Float32, "/battery/current", source._on_amps, 10)
                self.create_subscription(String, "/screen/motors", source._on_motors, 10)
                self.create_subscription(LaserScan, scan_topic, source._on_scan,
                                         qos_profile_sensor_data)

        try:
            from robot_control import ros_env
            ros_env.init_rclpy(rclpy)
        except Exception as exc:                                     # noqa: BLE001
            self.reason = "rclpy не инициализировался: %s" % exc
            print("! ros: %s" % self.reason)
            return
        try:
            node = Bridge()
        except Exception as exc:                                     # noqa: BLE001
            self.reason = "узел ROS 2 не создался: %s" % exc
            print("! ros: %s" % self.reason)
            return
        self.ok = True
        print("· ros: мост экрана запущен (/screen/state, /battery/*, /screen/motors, %s)"
              % scan_topic)
        # Свой executor: rclpy.spin() берёт глобальный executor процесса, а в
        # нём одновременно крутится мост лидара из веб-пульта. Два потока в
        # одном executor'е — гонка на его очередях и потерянные сканы.
        try:
            from rclpy.executors import SingleThreadedExecutor
        except ImportError:                                          # pragma: no cover
            executor = None
        try:
            if executor is None:
                rclpy.spin(node)
            else:
                executor = SingleThreadedExecutor()
                executor.add_node(node)
                try:
                    executor.spin()
                finally:
                    try:
                        executor.remove_node(node)
                    finally:
                        executor.shutdown()
        except Exception:                                            # noqa: BLE001
            self.ok = False

    def _on_state(self, msg):
        try:
            self.data.update(json.loads(msg.data))
        except Exception:                                            # noqa: BLE001
            pass

    def _on_volts(self, msg):
        self.data.setdefault("battery", {})["volts"] = float(msg.data)

    def _on_amps(self, msg):
        self.data.setdefault("battery", {})["amps"] = float(msg.data)

    def _on_motors(self, msg):
        try:
            self.data["motors"] = json.loads(msg.data)
        except Exception:                                            # noqa: BLE001
            pass

    def _on_scan(self, msg):
        try:
            self.scan = scan_points(msg)
            self.scan_at = time.time()
            try:
                from robot_control.lidar import LidarManager
                from robot_control.ros_lidar import laserscan_stamp
                LidarManager.get_instance().feed_scan_msg(
                    ranges=list(msg.ranges),
                    angle_min=float(msg.angle_min),
                    angle_max=float(msg.angle_max),
                    angle_increment=float(msg.angle_increment),
                    range_min=float(msg.range_min),
                    range_max=float(msg.range_max),
                    source_label="ros",
                    stamp=laserscan_stamp(msg),
                )
            except Exception:
                pass
        except Exception:                                            # noqa: BLE001
            pass

    def read(self):
        if self.fallback:
            return self.fallback.read()
        d = self.data
        volts = float(d.get("battery", {}).get("volts") or 0.0)
        amps = float(d.get("battery", {}).get("amps") or 0.0)
        return {
            "motors": d.get("motors") or [],
            "battery": pack_state(volts or PACK["nominalV"], amps),
            "cargo": d.get("cargo") or {"kg": 0, "closed": True},
            "mode": d.get("mode") or ("АВТОНОМНЫЙ РЕЖИМ" if self.ok else "ОЖИДАНИЕ ROS"),
            "route": d.get("route") or "—",
            "speedMps": d.get("speedMps") or 0.0,
            "powerKw": round((volts * abs(amps)) / 1000.0, 2),
            "linkOk": self.ok,
            # лидар в реальном времени: свежий скан или None (карта пустая)
            "lidar": self.scan if self.scan and time.time() - self.scan_at < LIDAR_MAX_AGE_S else None,
        }


# ============================================================================
# 4. Замок грузового отсека (PIN, блокировки, аудит)
# ============================================================================
class Vault:
    """PIN-хранилище: SHA-256 + соль, счётчик попыток, аудит с хеш-цепочкой."""

    def __init__(self, path=LOCK_FILE, default_pin=DEFAULT_PIN,
                 max_attempts=MAX_ATTEMPTS, lock_ms=LOCK_MS, clock=time.time):
        self.path = path
        self.default_pin = default_pin
        self.max_attempts = max_attempts
        self.lock_ms = lock_ms
        self.clock = clock
        self.lock = threading.Lock()
        self.data = self._load()

    # --- файл ---
    def _load(self):
        try:
            with open(self.path, "r", encoding="utf-8") as fh:
                raw = json.load(fh)
            if isinstance(raw, dict) and raw.get("pinHash"):
                raw.setdefault("audit", [])
                raw.setdefault("fails", 0)
                raw.setdefault("lockUntil", 0)
                return raw
        except (OSError, ValueError):
            pass
        return self._fresh()

    def _fresh(self):
        salt = secrets.token_hex(16)
        return {
            "version": 1, "salt": salt,
            "pinHash": self._hash(salt, self.default_pin),
            "fails": 0, "lockUntil": 0, "audit": [], "changedAt": time.time(),
        }

    def _persist(self):
        try:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            tmp = self.path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as fh:
                json.dump(self.data, fh, ensure_ascii=False, indent=2)
            os.replace(tmp, self.path)
        except OSError as exc:
            print("! не удалось сохранить %s: %s" % (self.path, exc))

    # --- крипто ---
    @staticmethod
    def _hash(salt, pin):
        return hashlib.sha256((salt + ":" + str(pin)).encode("utf-8")).hexdigest()

    def _audit(self, action, ok, detail=""):
        prev = self.data["audit"][-1]["hash"] if self.data["audit"] else "genesis"
        ts = self.clock()
        payload = "%s|%.0f|%s|%d|%s" % (prev, ts * 1000, action, 1 if ok else 0, detail)
        entry = {"ts": ts, "action": action, "ok": bool(ok), "detail": detail,
                 "prev": prev, "hash": hashlib.sha256(payload.encode("utf-8")).hexdigest()}
        self.data["audit"].append(entry)
        del self.data["audit"][:-200]

    def verify_audit(self):
        prev = "genesis"
        for i, e in enumerate(self.data["audit"]):
            if e.get("prev") != prev:
                return {"ok": False, "brokenAt": i}
            payload = "%s|%.0f|%s|%d|%s" % (prev, e["ts"] * 1000, e["action"],
                                            1 if e["ok"] else 0, e.get("detail", ""))
            if hashlib.sha256(payload.encode("utf-8")).hexdigest() != e.get("hash"):
                return {"ok": False, "brokenAt": i}
            prev = e["hash"]
        return {"ok": True, "brokenAt": -1}

    # --- логика ---
    def lock_remaining_ms(self, now=None):
        now = self.clock() if now is None else now
        return max(0, int((self.data.get("lockUntil", 0) - now) * 1000))

    def state(self, open_flag=False):
        rem = self.lock_remaining_ms()
        return {
            "open": bool(open_flag),
            "blocked": rem > 0,
            "remainingMs": rem,
            "attemptsLeft": max(0, self.max_attempts - int(self.data.get("fails", 0))),
            "changedAt": self.data.get("changedAt"),
        }

    def verify(self, pin):
        with self.lock:
            now = self.clock()
            if self.lock_remaining_ms(now) > 0:
                self._audit("unlock", False, "ввод заблокирован")
                self._persist()
                return {"ok": False, "reason": "blocked",
                        "remainingMs": self.lock_remaining_ms(now),
                        "attemptsLeft": 0}
            pin = re.sub(r"\D", "", str(pin or ""))
            if not 4 <= len(pin) <= 8:
                return {"ok": False, "reason": "format", "attemptsLeft": self.state()["attemptsLeft"]}
            if self._hash(self.data["salt"], pin) == self.data["pinHash"]:
                self.data["fails"] = 0
                self.data["lockUntil"] = 0
                self.data["lastOpenAt"] = now
                self._audit("unlock", True, "доступ разрешён")
                self._persist()
                return {"ok": True, "reason": "ok", "attemptsLeft": self.max_attempts}
            if self.data.get("lockUntil") and self.data["lockUntil"] <= now:
                self.data["fails"] = 0
                self.data["lockUntil"] = 0
            self.data["fails"] = int(self.data.get("fails", 0)) + 1
            if self.data["fails"] >= self.max_attempts:
                self.data["fails"] = 0
                self.data["lockUntil"] = now + self.lock_ms / 1000.0
                self._audit("unlock", False, "блокировка после %d попыток" % self.max_attempts)
                self._persist()
                return {"ok": False, "reason": "blocked", "remainingMs": self.lock_ms, "attemptsLeft": 0}
            self._audit("unlock", False, "неверный PIN")
            self._persist()
            return {"ok": False, "reason": "wrong",
                    "attemptsLeft": max(0, self.max_attempts - self.data["fails"])}

    def set_pin(self, current, new):
        res = self.verify(current)
        if not res.get("ok"):
            return {"ok": False, "reason": res.get("reason"), "detail": "текущий PIN неверен"}
        new = re.sub(r"\D", "", str(new or ""))
        if not 4 <= len(new) <= 8:
            return {"ok": False, "reason": "format", "detail": "новый PIN — 4…8 цифр"}
        with self.lock:
            self.data["salt"] = secrets.token_hex(16)
            self.data["pinHash"] = self._hash(self.data["salt"], new)
            self.data["changedAt"] = self.clock()
            self._audit("pin_change", True, "PIN изменён")
            self._persist()
        return {"ok": True}

    def audit(self, limit=20):
        items = self.data["audit"][-int(limit):][::-1]
        return [{k: v for k, v in e.items() if k != "hash"} for e in items]


def hardware_lock(action):
    """Реальный замок: внешняя команда из окружения (реле/соленоид/GPIO)."""
    cmd = os.environ.get("RUS_SLAM_LOCK_CMD_CLOSE" if action == "close" else "RUS_SLAM_LOCK_CMD")
    if not cmd:
        return "software"
    try:
        subprocess.Popen(cmd, shell=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        return "hardware"
    except OSError as exc:
        print("! замок: команда не выполнена (%s)" % exc)
        return "error"


# ============================================================================
# 5. Состояние приложения
# ============================================================================
class App:
    def __init__(self, source, vault, cargo_nominal_kg=80):
        self.source = source
        self.vault = vault
        self.cargo_nominal_kg = cargo_nominal_kg
        self.lock_open = False
        self.started = time.time()

    def snapshot(self):
        data = self.source.read()
        lock_state = self.vault.state(self.lock_open)
        cargo = dict(data.get("cargo") or {})
        cargo["closed"] = not self.lock_open
        # Вес груза — только если источник его реально передал (датчика пока нет):
        # номинальные 80 кг раньше подменяли отсутствующее значение.
        out = dict(data)
        out["cargo"] = cargo
        out["lock"] = lock_state
        out["source"] = getattr(self.source, "name", "unknown")
        out["uptimeSec"] = int(time.time() - self.started)
        out["ts"] = time.time()
        mgr_scan = None
        try:
            from robot_control.lidar import LidarManager
            mgr_scan = LidarManager.get_instance().get_scan()
        except Exception:
            pass
        if mgr_scan is not None:
            out["lidar"] = mgr_scan
            # Реальный скан (USB, ROS 2, HTTP). Демо-скана в системе нет.
            out["lidarDemo"] = False
        return out

    def open_lock(self, pin):
        res = self.vault.verify(pin)
        if res.get("ok"):
            self.lock_open = True
            res["hardware"] = hardware_lock("open")
            res["lock"] = self.vault.state(True)
        else:
            res["lock"] = self.vault.state(self.lock_open)
        return res

    def close_lock(self):
        if not self.lock_open:
            return {"ok": True, "lock": self.vault.state(False)}
        self.lock_open = False
        return {"ok": True, "hardware": hardware_lock("close"), "lock": self.vault.state(False)}


# ============================================================================
# 6. HTTP: статика + JSON API
# ============================================================================
class ApiHandler(SimpleHTTPRequestHandler):
    app = None                      # проставляется в main()

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=ROOT, **kwargs)

    # --- утилиты ---
    def _json(self, payload, code=200):
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _body(self):
        try:
            length = int(self.headers.get("Content-Length") or 0)
            raw = self.rfile.read(length) if length else b"{}"
            return json.loads(raw.decode("utf-8") or "{}")
        except (ValueError, UnicodeDecodeError, OSError):
            return {}

    # --- маршруты ---
    def do_GET(self):                                            # noqa: N802
        path = self.path.split("?", 1)[0]
        if path == "/api/state":
            return self._json({"ok": True, "data": self.app.snapshot()})
        if path == "/api/audit":
            limit = 20
            m = re.search(r"[?&]limit=(\d+)", self.path)
            if m:
                limit = max(1, min(200, int(m.group(1))))
            return self._json({"ok": True, "audit": self.app.vault.audit(limit),
                               "integrity": self.app.vault.verify_audit()})
        if path == "/api/health":
            return self._json({"ok": True, "source": getattr(self.app.source, "name", "?"),
                               "uptimeSec": int(time.time() - self.app.started),
                               "pinDefault": self.app.vault.default_pin})
        if path in ("/", "/index.htm", "/default.html"):
            self.send_response(302)
            self.send_header("Location", MAIN_PAGE)
            self.end_headers()
            return
        if path == "/console":
            self.send_response(302)
            self.send_header("Location", CONSOLE_PAGE)
            self.end_headers()
            return
        super().do_GET()

    def do_POST(self):                                           # noqa: N802
        path = self.path.split("?", 1)[0]
        body = self._body()
        if path == "/api/lock/open":
            res = self.app.open_lock(body.get("pin", ""))
            return self._json(res, 200 if res.get("ok") else 403)
        if path == "/api/lock/close":
            return self._json(self.app.close_lock())
        if path == "/api/lock/pin":
            res = self.app.vault.set_pin(body.get("current", ""), body.get("new", ""))
            if res.get("ok"):
                self.app.close_lock()
            return self._json(res, 200 if res.get("ok") else 403)
        return self._json({"ok": False, "error": "неизвестный метод"}, 404)

    # --- служебное ---
    def end_headers(self):
        self.send_header("Cache-Control", "no-store, must-revalidate")
        super().end_headers()

    def log_message(self, fmt, *args):
        status = str(args[1]) if len(args) > 1 else ""
        if status.startswith(("4", "5")):
            super().log_message(fmt, *args)


# ============================================================================
# 7. Запуск
# ============================================================================
KIOSK_CANDIDATES = ["chromium-browser", "chromium", "google-chrome",
                    "google-chrome-stable", "microsoft-edge", "firefox"]


def local_ips():
    try:
        return [ip for ip in socket.gethostbyname_ex(socket.gethostname())[2]
                if not ip.startswith("127.")]
    except OSError:
        return []


def launch_kiosk(url):
    exe = next((shutil.which(c) for c in KIOSK_CANDIDATES if shutil.which(c)), None)
    if not exe:
        print("! браузер не найден — откройте вручную:", url)
        return
    base = os.path.basename(exe)
    args = ([exe, "--kiosk", url] if "firefox" in base
            else [exe, "--kiosk", "--app=" + url, "--noerrdialogs", "--disable-infobars",
                  "--autoplay-policy=no-user-gesture-required"])
    try:
        subprocess.Popen(args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        print("· браузер открыт в киоск-режиме:", base)
    except OSError as exc:
        print("! не удалось открыть браузер:", exc)


def make_source(kind, ports):
    if kind == "serial":
        # Два двухканальных модуля fw30 = 2 USB-порта. Если не указали — открываем
        # /dev/ttyUSB0 и /dev/ttyUSB1; остальные порты (лидар, BMS) сканер не трогает.
        return SerialSource(ports or ["/dev/ttyUSB0", "/dev/ttyUSB1"])
    if kind == "ros":
        return RosSource()
    if kind == "auto":
        return RosSource()
    return NoSource()


def build_app(args):
    source = make_source(args.source, args.ports)
    vault = Vault(args.lock_file or LOCK_FILE, args.pin or DEFAULT_PIN,
                  max_attempts=args.max_attempts, lock_ms=int(args.lock_sec * 1000))
    return App(source, vault)


def main(argv=None):
    ap = argparse.ArgumentParser(description="BULKA_v1: основной экран робота и API")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--source", choices=["none", "serial", "ros", "auto"], default="auto",
                    help="источник данных; без робота значения пустые (демо-режима нет)")
    ap.add_argument("--ports", default="", help="UART-порты для --source serial, через запятую")
    ap.add_argument("--pin", default=DEFAULT_PIN, help="заводской PIN отсека (по умолчанию 7232)")
    ap.add_argument("--lock-file", default="", help="файл состояния замка (по умолчанию gui/state/lock.json)")
    ap.add_argument("--max-attempts", type=int, default=MAX_ATTEMPTS)
    ap.add_argument("--lock-sec", type=float, default=LOCK_MS / 1000.0)
    ap.add_argument("--kiosk", action="store_true",
                    help="опция: открыть основной экран браузером на дисплее робота (без рамок)")
    ap.add_argument("--open", action="store_true",
                    help="опция: открыть основной экран в браузере робота (с рамками)")
    ap.add_argument("--delay", type=float, default=1.2)
    ap.add_argument("--reset-pin", action="store_true", help="сбросить PIN к заводскому")
    args = ap.parse_args(argv)

    lock_path = args.lock_file or LOCK_FILE
    if args.reset_pin:
        try:
            os.remove(lock_path)
            print("· PIN сброшен к заводскому (%s)" % args.pin)
        except OSError:
            pass

    app = build_app(args)
    if not os.path.exists(lock_path):
        app.vault._persist()                                  # noqa: SLF001 — первичная запись
    ApiHandler.app = app

    server = ThreadingHTTPServer((args.host, args.port),
                                 partial(ApiHandler))
    url = "http://127.0.0.1:%d%s" % (args.port, MAIN_PAGE)

    print("BULKA_v1 · сервер борта: страницы и API (сам окон не открывает)")
    print("  источник данных : %s" % getattr(app.source, "name", "?"))
    print("  на роботе       : %s" % url)
    for ip in local_ips():
        print("  с планшета/ПК   : http://%s:%d%s" % (ip, args.port, MAIN_PAGE))
    print("  пульт (удалённо): http://127.0.0.1:%d%s" % (args.port, CONSOLE_PAGE))
    print("  API             : /api/state · /api/lock/open · /api/lock/close · /api/audit · /api/health")
    print("  дисплей робота  : страницу показывает deploy/rus-slam-display.service")
    print("                    (разово — флаг --kiosk); сервер только отдаёт данные")
    print("  Ctrl+C — остановить\n")

    if args.kiosk or args.open:
        def opener():
            time.sleep(max(0.0, args.delay))
            launch_kiosk(url) if args.kiosk else webbrowser.open(url)
        threading.Thread(target=opener, daemon=True).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n· остановлено оператором")
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
