"""Модуль датчиков: прошивка, протокол USB и его место в бортовом экране.

Что проверяем:

* распиновка и правила безопасности в скетче ``firmware/sensor_module`` —
  они заданы разводкой платы, а не кодом сервера;
* хост-симуляция `tests/firmware_sim/sensor_sim.cpp`: GY-87 на I²C, RC522 на SPI
  с картой в поле, лента, реле и серво замка. Сценарии идут в
  отдельных процессах, как после сброса платы;
* разбор кадров ``@S``/``@CARD``/``@EVT``/``@ACK`` сервером: те же числа, что
  печатает прошивка, включая CRC-16/Modbus;
* роли карт (администратор/пользователь), окно погрузки и переключение отсека
  картой — в прошивке, симуляции и на сервере;
* маршруты ``/api/sensor_module*``, курс на карте лидара и запрет движения при
  открытом отсеке.

Сборка настоящим avr-gcc проверяется отдельно и пропускается, если нет
``AVR_ROOT``/``CORE_ROOT`` и библиотеки Adafruit NeoPixel (см.
``firmware/tools/avr_build.py``).
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

from robot_control import sensor_module as sm
from robot_control.config import Config
from robot_control.kiosk_app import create_kiosk_app

ROOT = Path(__file__).resolve().parent.parent
SKETCH = ROOT / "firmware" / "sensor_module" / "sensor_module.ino"
SIM_DIR = ROOT / "tests" / "firmware_sim"


def _text() -> str:
    return SKETCH.read_text(encoding="utf-8")


def _const(name: str) -> str:
    match = re.search(r"\bconst\s+[\w: ]+?\b%s\s*=\s*([^;]+);" % re.escape(name), _text())
    assert match, name
    return match.group(1).strip()


def frame(payload: str) -> str:
    """Дописать CRC так, как это делает плата."""
    return "%s crc=%04X" % (payload, sm.crc16_modbus(payload))


def telemetry(**overrides) -> str:
    fields = {
        "fw": sm.SENSOR_PROTOCOL, "hdg": 0, "pitch": 0, "roll": 0, "gz": 0,
        "press": 69964, "temp": 150, "alt": 301674, "lock": 0,
        "light": 0, "dim": 80, "strip": 0, "cargo": 0, "rfid": 0, "cards": 0, "link": 1,
        "err": 0, "t": 1234,
    }
    fields.update(overrides)
    if fields["fw"] >= 5:
        fields.setdefault("doorclosed", 0)
    body = " ".join("%s=%s" % (key, value) for key, value in fields.items())
    return frame("@S " + body)


# ============================ прошивка: пины и правила ====================== #
def test_pinout_is_exactly_the_wired_one():
    """Распиновка задана разводкой: ошибка в пине — это сгоревший RC522."""
    text = _text()
    assert _const("RC522_SS_PIN") == "53"          # SPI Mega: SS
    assert _const("RC522_RST_PIN") == "9"
    assert _const("STRIP_PIN") == "6"
    assert _const("LOCK_SERVO_PIN") == "7"
    assert _const("DOOR_SWITCH_PIN") == "42"
    assert _const("BUZZER_PIN") == "44"
    assert int(_const("LOCK_CLOSED_ANGLE")) - int(_const("LOCK_OPEN_ANGLE")) == 90
    assert re.search(r"RELAY_PINS\[4\]\s*=\s*\{2,\s*3,\s*4,\s*5\}", text)
    # GY-87 на аппаратном I²C Mega: SDA = 20, SCL = 21 (Wire.begin() без аргументов).
    assert "Wire.begin()" in text and "Wire.begin(" not in text.replace("Wire.begin()", "")
    assert "SDA — 20" in text and "SCL — 21" in text


def test_rc522_is_fed_from_3v3_and_documented_as_such():
    """RC522 питается только от 3.3 В — 5 В на нём сжигает вход."""
    text = _text()
    assert "3.3 В" in text or "3.3V" in text
    assert "3.3 В!" in text or "3.3 В" in text
    # Никакого питания RC522 от пинов Mega в коде нет: только сигналы.
    assert "RC522_VCC" not in text


def test_relay_order_matches_vehicle_wiring_without_changing_protocol_bits():
    text = _text()
    apply = text[text.index("void applyRelays("):text.index("//: Насколько далеко", text.index("void applyRelays("))]
    assert re.search(r"relayWrite\(0,\s*\(mask & LIGHT_HEAD\)", apply)
    # Каналы 2 и 4 переставлены по разводке: D3 — правый поворотник, D5 — стопы.
    assert re.search(r"relayWrite\(1,\s*\(mask & LIGHT_RIGHT\)", apply)
    assert re.search(r"relayWrite\(2,\s*\(mask & LIGHT_LEFT\)", apply)
    assert re.search(r"relayWrite\(3,\s*\(mask & LIGHT_STOP\)", apply)
    assert re.search(r"LIGHT_HEAD\s*=\s*1\s*<<\s*0", text)
    assert re.search(r"LIGHT_STOP\s*=\s*1\s*<<\s*1", text)


def test_buzzer_check_command_is_short_and_touches_nothing_else():
    """Кнопка проверки зуммера: команда buzz, короткий тон, без света и замка."""
    text = _text()
    command = text[text.index('strcmp_P(word, PSTR("buzz"))'):text.index('strcmp_P(word, PSTR("lock"))')]
    assert "buzz(BUZZ_TEST_MS)" in command
    assert "emitAck(\"buzz\", true)" in command
    assert "light_state" not in command and "lockSet" not in command
    assert sm.command_buzz() == "buzz"


def test_lock_open_warning_is_about_the_bolt_not_the_door_switch():
    """Напоминание про открытый замок: время от открытия, концевик не в счёте."""
    text = _text()
    assert _const("LOCK_OPEN_WARN_MS") == "10000"
    check = text[text.index("bool lockOpenTooLong("):text.index("void lockApply(")]
    # Решение смотрит только на lock_open и время открытия, не на door_closed.
    assert "lock_open" in check and "lock_opened_ms" in check
    assert "door_closed" not in check and "DOOR_SWITCH_PIN" not in check
    # Новое открытие начинает отсчёт заново, а закрытие сбрасывает флаги.
    opened = text[text.index("void lockOpened("):text.index("void lockSet(")]
    assert "lock_opened_ms = now" in opened and "lock_warn_done = false" in opened
    # Рисунок: три коротких гудка с паузой — не одиночный писк карты.
    assert _const("LOCK_WARN_BEEPS") == "3"
    assert int(_const("LOCK_WARN_ON_MS")) < int(_const("LOCK_WARN_PAUSE_MS"))
    # Тик зуммера вызывается в loop и не задваивается в doorTick.
    loop = text[text.index("void loop()"):]
    assert "buzzerTick(now);" in loop
    door = text[text.index("void doorTick("):text.index("//: Замок открыт дольше")]
    assert "BUZZER_PIN" not in door


def test_lock_warning_parser_accepts_old_firmware_without_warn_field():
    """Старый кадр без warn= — это не ошибка и не выдуманное предупреждение."""
    fields = dict(fw=5, hdg=0, pitch=0, roll=0, gz=0, press=69964, temp=150, alt=301674,
                  lock=1, doorclosed=1, light=0, dim=80, strip=1, nleds=73,
                  cargo=0, rfid=0, cards=0, link=1, err=0, t=100)
    plain = frame("@S " + " ".join("%s=%s" % item for item in fields.items()))
    parsed = sm.parse_telemetry(plain)
    assert parsed["warnMask"] == 0 and parsed["warnings"] == []
    fields["warn"] = 1
    warned = sm.parse_telemetry(frame("@S " + " ".join("%s=%s" % item for item in fields.items())))
    assert warned["warnMask"] == 1 and warned["warnings"] == ["замок открыт слишком долго"]


def test_relays_and_strip_are_off_after_reset_and_watchdog_runs():
    """После сброса свет выключен, замок закрыт; watchdog включён и кормится."""
    text = _text()
    setup = text[text.index("void setup()"):text.index("void loop()")]
    assert "relayWrite(i, false)" in setup      # реле выключены до датчиков
    assert "lockSet(false, 0)" in setup         # замок закрыт
    assert "strip.clear()" in setup
    assert "wdt_enable(WDTO_2S)" in setup
    loop = text[text.index("void loop()"):]
    assert "wdt_reset()" in loop


def test_sketch_avoids_heap_and_blocking_prints():
    """Как и в прошивке колёс: без String и без Serial.print в обход буфера."""
    text = _text()
    assert "String " not in text
    assert "Serial.print" not in text
    assert "malloc(" not in text and "new " not in text
    # Обмен с картой неблокирующий: ожидание ответа идёт через rcPoll, а не
    # циклом do/while внутри обмена.
    assert "rcStart(" in text and "rcPoll(" in text
    assert "do {" not in text.split("void rcPoll")[0].split("bool rcTransceive")[-1]


def test_sketch_version_matches_server_protocol():
    assert int(_const("SENSOR_PROTOCOL")) == sm.SENSOR_PROTOCOL == 6
    assert {3, 4, 5, 6} <= set(sm.SENSOR_PROTOCOLS)


def test_led_strip_is_wired_73_leds_under_the_frame():
    """Лента смонтирована: 73 диода снизу рамы, включена по умолчанию.

    Отключение осталось возможным для платы без ленты — флагом сборки
    -DSENSOR_STRIP_ENABLED=0, и тогда D6 прижат к земле.
    """
    text = _text()
    # Лента смонтирована (73 диода внизу рамы), но остаётся выключаемой
    # сборкой: снятую ленту не должны «озвучивать» пиксели и линия D6.
    assert re.search(r"#ifndef SENSOR_STRIP_ENABLED\s*\n#define SENSOR_STRIP_ENABLED 1", text)
    assert "-DSENSOR_STRIP_ENABLED=0" in text
    # Длина переопределяется сборкой, но по умолчанию ровно 73 диода.
    assert re.search(r"#define SENSOR_STRIP_LEDS 73", text)
    assert re.search(r"static const uint16_t STRIP_LEDS = SENSOR_STRIP_LEDS;", text)
    # Светит вниз: это подсветка пола, и в коде это записано, чтобы никто не
    # принял её за габаритный огонь на уровне глаз.
    assert "светят вниз" in text or "светят ВНИЗ" in text
    # Подсветка снизу ограничена по току: 73 белых диода на полной яркости
    # это ~4,4 А, поэтому яркость урезается бюджетом.
    assert "STRIP_BUDGET_MA" in text and "stripBudgetScale" in text
    budget = re.search(r"STRIP_BUDGET_MA = (\d+);", text)
    assert budget and int(budget.group(1)) < 73 * 60
    # Линия данных не остаётся в воздухе и при отключённой ленте.
    assert "digitalWrite(STRIP_PIN, LOW)" in text
    assert re.search(r"static const bool STRIP_ENABLED = SENSOR_STRIP_ENABLED != 0;", text)
    # Без ленты пиксели не пишутся, а линия данных прижата к земле.
    strip_fn = text[text.index("void applyStrip"):text.index("void lightsRefresh")]
    assert strip_fn.index("if (!STRIP_ENABLED) return;") < strip_fn.index("if (strip_mode ==")
    setup = text[text.index("void setup()"):text.index("void loop()")]
    assert "if (STRIP_ENABLED) {" in setup and "digitalWrite(STRIP_PIN, LOW)" in setup
    # Команда strip принимается и без ленты: сервер не должен получать отказ.
    assert 'strcmp_P(word, PSTR("strip"))' in text
    # Признак ленты уезжает в телеметрию — экран не обещает габаритов зря.
    assert "strip=%d" in text


# ============================== хост-симуляция ============================== #
def _compiler() -> str | None:
    return shutil.which(os.environ.get("CXX", "g++")) or shutil.which("clang++")


def _build(binary: Path, *, strip: bool = False) -> Path:
    """Собрать хост-симуляцию: по умолчанию без ленты, с флагом — с лентой."""
    compiler = _compiler()
    if not compiler:
        pytest.skip("нет g++/clang++ — симуляция модуля датчиков пропущена")
    command = [compiler, "-std=c++17", "-O1", "-w"]
    # В прошивке лента теперь включена по умолчанию, поэтому «плата без ленты»
    # задаётся явно: -DSENSOR_STRIP_ENABLED=0.
    command.append("-DSENSOR_STRIP_ENABLED=1" if strip else "-DSENSOR_STRIP_ENABLED=0")
    command += ["-I", str(SIM_DIR / "stubs"), str(SIM_DIR / "sensor_sim.cpp"),
                "-o", str(binary)]
    result = subprocess.run(command, capture_output=True, text=True, timeout=300)
    assert result.returncode == 0, result.stderr[-4000:]
    return binary


@pytest.fixture(scope="module")
def simulator(tmp_path_factory):
    return _build(tmp_path_factory.mktemp("sensor-sim") / "sensor_sim")


@pytest.fixture(scope="module")
def simulator_with_strip(tmp_path_factory):
    return _build(tmp_path_factory.mktemp("sensor-sim-strip") / "sensor_sim", strip=True)


def test_firmware_simulation_scenarios(simulator):
    result = subprocess.run([str(simulator)], capture_output=True, text=True, timeout=900)
    report = result.stdout + "\n" + result.stderr[-6000:]
    assert result.returncode == 0, report
    summary = re.search(r"(\d+)/(\d+) сценариев прошли", result.stdout)
    assert summary and summary.group(1) == summary.group(2), report
    # Свет, замок, карты, компас и отказы датчиков — все сценарии на месте.
    assert int(summary.group(2)) >= 14, report


def test_firmware_with_the_strip_wired_still_paints_it(simulator_with_strip):
    """Ленту подключат позже: тот же скетч с флагом сборки должен её красить."""
    result = subprocess.run([str(simulator_with_strip)], capture_output=True, text=True,
                            timeout=900)
    report = result.stdout + "\n" + result.stderr[-6000:]
    assert result.returncode == 0, report
    summary = re.search(r"(\d+)/(\d+) сценариев прошли", result.stdout)
    assert summary and summary.group(1) == summary.group(2), report


def test_simulated_frames_parse_with_the_server_parser(simulator):
    """Кадры платы разбираются тем же кодом, что и на экране."""
    result = subprocess.run([str(simulator), "dump"], capture_output=True, text=True, timeout=300)
    assert result.returncode == 0, result.stderr[-2000:]
    kinds: dict[str, int] = {}
    cards: list[dict] = []
    acks: list[dict] = []
    telemetry_frames: list[dict] = []
    for line in result.stdout.splitlines():
        if not line.strip():
            continue
        parsed = sm.parse_line(line)
        assert parsed is not None, line
        kinds[parsed["kind"]] = kinds.get(parsed["kind"], 0) + 1
        if parsed["kind"] == "telemetry":
            telemetry_frames.append(parsed)
        elif parsed["kind"] == "card":
            cards.append(parsed)
        elif parsed["kind"] == "ack":
            acks.append(parsed)
    assert telemetry_frames, result.stdout[-2000:]
    assert kinds.get("note", 0) >= 1
    assert acks and all(item["cmd"] for item in acks)
    granted = [item for item in cards if item["granted"]]
    denied = [item for item in cards if not item["granted"]]
    assert granted and granted[0]["uid"] == "A1B2C3D4"
    assert denied and denied[0]["uid"] == "11223344"
    # Барометр опрашивается 2 раза в секунду: в первых кадрах давления ещё нет.
    measured = [item for item in telemetry_frames if item["pressurePa"]]
    assert measured, "ни одного замера барометра за сценарий"
    for item in telemetry_frames:
        assert item["protocol"] == sm.SENSOR_PROTOCOL
        assert -360 <= item["heading"] <= 360
        if item["pressurePa"]:
            # Пример замера из даташита BMP180: UT = 27898, UP = 23843.
            assert item["pressurePa"] == 69964
            assert item["temperatureC"] == 15.0


def test_avr_build_when_toolchain_available():
    """Сборка avr-gcc — только если есть ядро Arduino и библиотека ленты."""
    if not (os.environ.get("AVR_ROOT") and os.environ.get("CORE_ROOT")):
        pytest.skip("нет AVR_ROOT/CORE_ROOT — сборка avr-gcc пропущена")
    if not os.environ.get("NEOPIXEL_ROOT"):
        pytest.skip("нет NEOPIXEL_ROOT (Adafruit_NeoPixel) — сборка avr-gcc пропущена")
    result = subprocess.run(
        ["python3", str(ROOT / "firmware" / "tools" / "avr_build.py"), str(SKETCH)],
        capture_output=True, text=True, timeout=600,
    )
    assert result.returncode == 0, result.stdout[-4000:] + result.stderr[-2000:]


# ============================== разбор кадров =============================== #
def test_telemetry_parses_into_degrees_and_flags():
    parsed = sm.parse_telemetry(telemetry(hdg=12345, pitch=-120, roll=35, gz=12,
                                          lock=1, light=0b00101, dim=128,
                                          rfid=1, cards=2, err=0b1000, t=98765))
    assert parsed["heading"] == 123.45
    assert parsed["pitch"] == -1.2 and parsed["roll"] == 0.35
    assert parsed["gyroZ"] == 1.2
    assert parsed["pressureHpa"] == 699.6
    assert parsed["altitudeM"] == 3016.74
    assert parsed["lockOpen"] is True
    assert parsed["doorClosed"] is False
    assert parsed["lights"] == {"head": True, "stop": False, "left": True,
                                "right": False, "dim": False}
    assert parsed["stripEnabled"] is False        # лента пока не подключена
    assert parsed["windowKind"] == "none" and parsed["windowActive"] is False
    assert parsed["rfid"] == "granted" and parsed["cards"] == 2
    assert parsed["errors"] == ["RC522"]
    assert parsed["uptimeMs"] == 98765


def test_broken_crc_is_rejected():
    line = telemetry()
    broken = line[:-1] + ("0" if line[-1] != "0" else "1")
    with pytest.raises(sm.SensorFrameError):
        sm.parse_telemetry(broken)


def test_truncated_or_alien_frames_are_rejected():
    good = telemetry()
    without_lock = good.replace(" lock=0", "")
    with pytest.raises(sm.SensorFrameError):
        sm.parse_telemetry(without_lock)          # поле пропало — кадр не наш
    # Старая прошивка (fw3) ещё присылает door=: лишнее поле не мешает.
    legacy = telemetry(fw=3, door=0)
    assert sm.parse_telemetry(legacy)["lockOpen"] is False
    # Плата новее сервера: та же форма кадра, но другая версия протокола.
    alien = good.replace("fw=%d" % sm.SENSOR_PROTOCOL, "fw=%d" % (sm.SENSOR_PROTOCOL + 1))
    assert alien != good
    with pytest.raises(sm.SensorFrameError):
        sm.parse_telemetry(alien)
    with pytest.raises(sm.SensorFrameError):
        sm.parse_line("hello world")
    with pytest.raises(sm.SensorFrameError):
        sm.parse_telemetry("")
    assert sm.parse_line("   ") is None
    assert sm.parse_line("# SENSORS: карта записана") == {
        "kind": "note", "text": "SENSORS: карта записана"}


def test_out_of_range_values_are_rejected():
    with pytest.raises(sm.SensorFrameError):
        sm.parse_telemetry(telemetry(hdg=40000))
    with pytest.raises(sm.SensorFrameError):
        sm.parse_telemetry(telemetry(dim=300))
    with pytest.raises(sm.SensorFrameError):
        sm.parse_telemetry(telemetry(cards=40))
    with pytest.raises(sm.SensorFrameError):
        sm.parse_telemetry(telemetry(rfid=9))
    with pytest.raises(sm.SensorFrameError):
        sm.parse_telemetry(telemetry(light=64))
    with pytest.raises(sm.SensorFrameError):
        sm.parse_telemetry(telemetry(cargo=7))


def test_pitch_and_roll_use_their_physical_angle_ranges():
    parsed = sm.parse_telemetry(telemetry(pitch=-9000, roll=18000))
    assert parsed["pitch"] == -90.0 and parsed["roll"] == 180.0
    with pytest.raises(sm.SensorFrameError, match="pitch вне пределов"):
        sm.parse_telemetry(telemetry(pitch=9002))
    with pytest.raises(sm.SensorFrameError, match="roll вне пределов"):
        sm.parse_telemetry(telemetry(roll=-18001))


def test_card_event_and_uid_validation():
    parsed = sm.parse_card(frame("@CARD uid=a1b2c3d4 ok=1 act=open role=admin why=none "
                                "cards=2 t=1000"))
    assert parsed["uid"] == "A1B2C3D4" and parsed["granted"] is True
    assert parsed["role"] == "admin" and parsed["roleTitle"] == "администратор"
    assert parsed["action"] == "open" and parsed["reason"] == "none"
    assert parsed["cards"] == 2 and parsed["atMs"] == 1000
    # Отказ по роли: пользователь без окна погрузки.
    denied = sm.parse_card(frame("@CARD uid=A1B2C3D4 ok=0 act=deny role=user why=cargo "
                                 "cards=1 t=2000"))
    assert denied["granted"] is False and denied["action"] == "deny"
    assert denied["reason"] == "cargo" and denied["reasonTitle"] == "нет окна погрузки или выгрузки"
    # Старый кадр без новых полей тоже читается: роль неизвестна, действий нет.
    legacy = sm.parse_card(frame("@CARD uid=A1B2C3D4 ok=1 cards=2 t=1000"))
    assert legacy["role"] == "none" and legacy["action"] == "none"
    with pytest.raises(sm.SensorFrameError):
        sm.parse_card(frame("@CARD uid=XYZ ok=1 cards=0 t=1"))
    with pytest.raises(sm.SensorFrameError):
        sm.parse_card(frame("@CARD uid=A1B2C3D4 ok=1 role=root cards=1 t=1"))
    with pytest.raises(sm.SensorFrameError):
        sm.parse_card(frame("@CARD uid=A1B2C3D4 ok=1 act=steal cards=1 t=1"))


def test_card_list_frames_carry_roles():
    info = sm.parse_line(frame("@CARDINFO idx=1 uid=A1B2C3D4 role=admin total=2 t=10"))
    assert info == {"kind": "cardinfo", "end": False, "idx": 1, "uid": "A1B2C3D4",
                    "role": "admin", "roleTitle": "администратор", "total": 2, "atMs": 10}
    end = sm.parse_line(frame("@CARDINFO end=1 total=2 t=11"))
    assert end == {"kind": "cardinfo", "end": True, "total": 2, "atMs": 11}
    with pytest.raises(sm.SensorFrameError):
        sm.parse_cardinfo(frame("@CARDINFO idx=1 uid=A1B2C3D4 role=root total=2 t=10"))


def test_event_and_ack_frames():
    event = sm.parse_event(frame("@EVT kind=lock open=1 t=42"))
    assert event == {"event": "lock", "open": True, "atMs": 42}
    assert sm.parse_line(frame("@EVT kind=lock open=1 t=42")) == {
        "kind": "event", "event": "lock", "open": True, "atMs": 42}
    # Кадра о двери больше нет: концевик не подключён.
    with pytest.raises(sm.SensorFrameError):
        sm.parse_event(frame("@EVT kind=door open=1 t=42"))
    ack = sm.parse_ack(frame("@ACK id=7 cmd=lock ok=1 t=99"))
    assert ack == {"id": 7, "cmd": "lock", "ok": True, "atMs": 99}
    with pytest.raises(sm.SensorFrameError):
        sm.parse_event(frame("@EVT kind=lidar open=1 t=1"))


# ============================== команды ==================================== #
def test_commands_are_validated_before_they_reach_the_board():
    assert sm.command_light("head", True) == "light head on"
    assert sm.command_light("LEFT", False) == "light left off"
    assert sm.command_lights_all(False) == "light all off"
    assert sm.command_dim(120) == "dim 120"
    assert sm.command_lock(True) == "lock open"
    assert sm.command_lock(True, 3) == "lock open 3"
    assert sm.command_lock(False) == "lock close"
    assert sm.command_card("add", "a1b2c3d4", "admin") == "card add A1B2C3D4 admin"
    assert sm.command_card("add", "a1b2c3d4") == "card add A1B2C3D4 user"
    assert sm.command_card("role", "a1b2c3d4", "USER") == "card role A1B2C3D4 user"
    assert sm.command_card("learn", role="admin") == "card learn admin"
    assert sm.command_card("del", "a1b2c3d4") == "card del A1B2C3D4"
    assert sm.command_card("list") == "card list"
    assert sm.command_lock(True, hold=True) == "lock hold"
    assert sm.command_cargo("load") == "cargo load"
    assert sm.command_cargo("unload", 30) == "cargo unload 30"
    assert sm.command_cargo("end") == "cargo end"
    assert sm.command_mag("start") == "mag cal start"
    for bad in (lambda: sm.command_light("brake", True),
                lambda: sm.command_dim(256),
                lambda: sm.command_lock(True, 30),
                lambda: sm.command_card("add", "zz"),
                lambda: sm.command_card("steal"),
                lambda: sm.command_card("add", "A1B2C3D4", "root"),
                lambda: sm.command_card("learn", role="root"),
                lambda: sm.command_cargo("drive"),
                lambda: sm.command_cargo("load", 0),
                lambda: sm.command_cargo("load", 1000),
                lambda: sm.command_mag("go")):
        with pytest.raises(ValueError):
            bad()


# ============================== клиент платы =============================== #
class FakeSerial:
    def __init__(self):
        self.written: list[bytes] = []
        self.incoming: list[bytes] = []
        self.closed = False
        self.fail = False

    def readline(self):
        if self.fail:
            raise OSError("USB отвалился")
        return self.incoming.pop(0) if self.incoming else b""

    def write(self, data):
        self.written.append(data)
        return len(data)

    def flush(self):
        pass

    def close(self):
        self.closed = True


class FakeClock:
    def __init__(self, now: float = 0.0):
        self.now = now

    def __call__(self) -> float:
        return self.now


def make_module(serial_port: FakeSerial | None = None, clock: FakeClock | None = None):
    port = serial_port or FakeSerial()
    clock = clock or FakeClock()
    module = sm.SensorModule("/dev/ttyACM2", serial_factory=lambda *a, **k: port, clock=clock)
    module.open()
    return module, port, clock


def test_state_is_built_from_telemetry_and_goes_stale():
    module, serial_port, clock = make_module()
    clock.now = 10.0
    module.feed(telemetry(hdg=9000, cards=1, link=1))
    state = module.state()
    assert state["ok"] is True and state["stale"] is False
    assert state["heading"] == 90.0 and state["cards"] == 1
    assert state["port"] == "/dev/ttyACM2" and state["configured"] is True
    clock.now = 14.0
    stale = module.state()
    assert stale["stale"] is True and stale["ok"] is False
    assert stale["ageMs"] == 4000


def test_state_without_any_frame_is_not_an_error_but_not_ok():
    module, _, _ = make_module()
    state = module.state()
    assert state["ok"] is False and state["heading"] is None
    assert state["configured"] is True and state["errors"] == []
    assert state["windowKind"] == "none" and state["windowActive"] is False
    assert state["cardList"] == [] and state["cardListKnown"] is False


def test_bad_frames_are_counted_and_do_not_change_state():
    module, _, clock = make_module()
    module.feed(telemetry(hdg=18000))
    before = module.state()["heading"]
    assert module.feed(telemetry(hdg=0)[:-1] + "!") is None
    state = module.state()
    assert state["heading"] == before
    assert state["badFrames"] == 1


def test_card_list_is_collected_from_cardinfo_frames():
    module, _, clock = make_module()
    clock.now = 3.0
    module.feed(telemetry())
    module.card("list")
    module.feed(frame("@CARDINFO idx=1 uid=A1B2C3D4 role=admin total=2 t=10"))
    module.feed(frame("@CARDINFO idx=2 uid=11223344 role=user total=2 t=10"))
    state = module.state()
    assert [item["uid"] for item in state["cardList"]] == ["A1B2C3D4", "11223344"]
    assert [item["role"] for item in state["cardList"]] == ["admin", "user"]
    assert state["cardListKnown"] is False              # терминатора ещё не было
    module.feed(frame("@CARDINFO end=1 total=2 t=11"))
    state = module.state()
    assert state["cardListKnown"] is True
    # Новая команда list начинает список заново, а не дописывает старый.
    module.card("list")
    assert module.state()["cardList"] == []
    module.feed(frame("@CARDINFO idx=1 uid=A1B2C3D4 role=admin total=1 t=12"))
    module.feed(frame("@CARDINFO end=1 total=1 t=12"))
    assert [item["uid"] for item in module.state()["cardList"]] == ["A1B2C3D4"]


def test_empty_card_list_is_known_after_the_board_sends_its_terminator():
    module, _, _ = make_module()
    module.feed(frame("@CARDINFO end=1 total=0 t=11"))  # unsolicited boot banner
    assert module.state()["cardListKnown"] is True
    module.card("list")
    assert module.state()["cardListKnown"] is False
    module.feed(frame("@CARDINFO end=1 total=0 t=12"))
    state = module.state()
    assert state["cardList"] == []
    assert state["cardListKnown"] is True


def test_cargo_window_comes_from_telemetry():
    module, _, clock = make_module()
    clock.now = 1.0
    module.feed(telemetry(cargo=1))
    state = module.state()
    assert state["windowKind"] == "load" and state["windowActive"] is True
    module.feed(telemetry(cargo=2))
    assert module.state()["windowKind"] == "unload"
    module.feed(telemetry(cargo=0))
    assert module.state()["windowActive"] is False


def test_switch_requires_fresh_fw5_telemetry_even_if_an_ack_is_recent():
    module, _, clock = make_module()
    for fw in (3, 4):
        module.feed(telemetry(fw=fw, lock=0, door=1))
        assert module.state()["doorClosed"] is None
    module.feed(telemetry(lock=1, doorclosed=1))
    assert module.state()["lockOpen"] and module.state()["doorClosed"]
    clock.now += sm.STALE_AFTER_S + 1
    module.feed(frame("@ACK cmd=lock id=3 ok=1 t=12"))
    assert module.state()["connected"] and module.state()["doorClosed"] is None
    with pytest.raises(sm.SensorFrameError):
        sm.parse_telemetry(telemetry(doorclosed=2))


def test_scanned_uids_are_not_the_enrollment_list():
    module, port, _ = make_module()
    uids = ["AABBCCDD", "AABBCCDD001122", "AABBCCDD001122010203"]
    for uid in uids:
        module.feed(frame(f"@CARD uid={uid} ok=0 act=deny role=none why=unknown cards=0 t=1"))
    for i in range(30):
        module.feed(frame(f"@ACK cmd=stat id={i} ok=1 t=12"))
    assert [x["uid"] for x in module.state()["recentCards"]] == uids
    assert module.state()["cardList"] == []
    assert port.written == []  # чтение не посылает команд записи
    module.card("add", uids[1], "admin")
    assert port.written == [b"card add AABBCCDD001122 admin\r\n"]
    assert sm.parse_cardinfo(frame(f"@CARDINFO idx=1 uid={uids[1]} role=admin total=1 t=13"))["uid"] == uids[1]
    assert sm.command_card("add", uids[2], "admin") == f"card add {uids[2]} admin"
    for bad in ("AABBCCD", "AABBCCDD11", "AABBCCDD00112233", "AABBCCDD00112Z"):
        with pytest.raises(ValueError):
            module.card("add", bad, "admin")


def test_cards_acks_and_events_are_kept_for_the_screen():
    module, _, clock = make_module()
    module.feed(frame("@CARD uid=A1B2C3D4 ok=1 cards=1 t=5"))
    module.feed(frame("@EVT kind=lock open=1 t=6"))
    module.feed(frame("@ACK id=3 cmd=lock ok=1 t=7"))
    state = module.state()
    assert state["lastCard"]["uid"] == "A1B2C3D4" and state["lastCard"]["granted"] is True
    assert state["lastAck"]["cmd"] == "lock" and state["lastAck"]["ok"] is True
    assert state["connected"] is True and state["ok"] is False
    assert state["connectionSource"] == "ack"
    assert [item["kind"] for item in state["events"]] == ["card", "event", "ack"]


def test_recent_ack_confirms_connection_but_expires_without_telemetry():
    module, _, clock = make_module()
    module.feed(frame("@ACK id=3 cmd=light ok=1 t=7"))
    assert module.state()["connected"] is True
    clock.now = sm.ACK_CONNECTED_AFTER_S + 0.1
    state = module.state()
    assert state["ok"] is False and state["connected"] is False


def test_commands_go_out_as_crlf_lines():
    module, serial_port, _ = make_module()
    module.light("head", True)
    module.lock(True, 2)
    module.card("list")
    module.set_dim(200)
    module.mag_calibration("stop")
    module.card("add", "a1b2c3d4", "admin")
    module.cargo("load", 15)
    module.lock(True, hold=True)
    assert serial_port.written == [
        b"light head on\r\n", b"lock open 2\r\n", b"card list\r\n",
        b"dim 200\r\n", b"mag cal stop\r\n",
        b"card add A1B2C3D4 admin\r\n", b"cargo load 15\r\n", b"lock hold\r\n",
    ]


def test_compass_snapshot_for_the_map():
    module, _, clock = make_module()
    clock.now = 5.0
    module.feed(telemetry(hdg=27000, lock=1, err=0))
    compass = module.compass()
    assert compass["ok"] is True and compass["heading"] == 270.0
    assert compass["lockOpen"] is True and "doorOpen" not in compass
    assert compass["errors"] == [] and compass["port"] == "/dev/ttyACM2"


def test_module_without_frames_reports_not_ok_in_compass():
    module, _, _ = make_module()
    compass = module.compass()
    assert compass["ok"] is False and compass["heading"] is None


def test_port_comes_only_from_the_environment():
    assert sm.sensor_port({}) is None
    assert sm.sensor_port({"RC_SENSOR_PORT": "  "}) is None
    assert sm.sensor_port({"RC_SENSOR_PORT": "/dev/ttyACM3"}) == "/dev/ttyACM3"
    assert sm.open_sensor_module({}) is None
    module = sm.open_sensor_module({"RC_SENSOR_PORT": "/dev/ttyACM3"})
    assert module is not None and module.port == "/dev/ttyACM3"


def test_reader_thread_reconnects_after_usb_failure():
    port = FakeSerial()
    port.incoming.append((telemetry(hdg=100) + "\r\n").encode("ascii"))
    module = sm.SensorModule("/dev/ttyACM1", serial_factory=lambda *a, **k: port,
                             clock=FakeClock())
    module.start()
    for _ in range(200):
        if module.state()["heading"] is not None:
            break
        import time as _time
        _time.sleep(0.01)
    assert module.state()["heading"] == 1.0
    module.stop()
    assert port.closed is True


# ============================== бортовой экран ============================== #
@pytest.fixture
def kiosk_app(config: Config):
    application = create_kiosk_app(config)
    application.config.update(TESTING=True)
    yield application
    module = application.extensions.get("rc_sensor_module")
    if module is not None:
        module.stop()


class FakeVault:
    def __init__(self, pin="1234"):
        self.pin = pin
        self.failures = 0

    def verify(self, pin):
        if str(pin) == self.pin:
            return {"ok": True, "lock": {"locked": True}}
        self.failures += 1
        return {"ok": False, "reason": "wrong", "lock": {"locked": True}}


class FakeModule:
    """Модуль без порта: запоминает команды и отдаёт заданное состояние."""

    def __init__(self):
        self.calls: list[tuple] = []
        self.frame = sm.parse_telemetry(telemetry(hdg=12345, cards=1, light=1))

    def state(self):
        return {"configured": True, "ok": True, "port": "/dev/ttyACM9",
                **{key: value for key, value in self.frame.items() if key != "kind"}}

    def compass(self):
        return {"ok": True, "heading": 123.45, "port": "/dev/ttyACM9", "stale": False,
                "lockOpen": False, "errors": []}

    def light(self, name, on):
        sm.command_light(name, on)          # валидация — как у настоящего клиента
        self.calls.append(("light", name, on))

    def lights_all(self, on):
        self.calls.append(("lights_all", on))

    def buzz(self):
        sm.command_buzz()
        self.calls.append(("buzz",))

    def set_dim(self, level):
        sm.command_dim(level)
        self.calls.append(("dim", level))

    def strip_mode(self, mode):
        sm.command_strip_mode(mode)         # опечатка не должна дойти до платы
        self.calls.append(("strip", mode))

    def lock(self, open_, seconds=None, *, hold=False):
        sm.command_lock(open_, seconds, hold=hold)
        self.calls.append(("lock", open_, seconds, hold))

    def cargo(self, kind, minutes=None):
        sm.command_cargo(kind, minutes)
        self.calls.append(("cargo", kind, minutes))

    def card(self, action, uid=None, role=None):
        sm.command_card(action, uid, role)
        self.calls.append(("card", action, uid, role))

    def rfid(self, on=True):
        sm.command_rfid(on)                 # валидация — как у настоящего клиента
        self.calls.append(("rfid", on))

    def mag_calibration(self, action):
        sm.command_mag(action)
        self.calls.append(("mag", action))

    def stop(self):
        pass


def test_sensor_endpoint_reports_missing_port(kiosk_app):
    client = kiosk_app.test_client()
    response = client.get("/api/sensor_module")
    assert response.status_code == 200
    data = response.get_json()["data"]
    assert data["configured"] is False and data["ok"] is False
    assert "RC_SENSOR_PORT" in data["error"]


def test_sensor_endpoint_returns_heading_and_lights(kiosk_app):
    module = FakeModule()
    kiosk_app.extensions["rc_sensor_module"] = module
    data = kiosk_app.test_client().get("/api/sensor_module").get_json()["data"]
    assert data["ok"] is True and data["heading"] == 123.45
    assert data["lights"]["head"] is True and data["cards"] == 1


def test_lights_take_bool_and_reject_unknown_names(kiosk_app):
    module = FakeModule()
    kiosk_app.extensions["rc_sensor_module"] = module
    client = kiosk_app.test_client()
    assert client.post("/api/sensor_module/lights",
                       json={"light": "head", "on": True}).status_code == 200
    assert module.calls[-1] == ("light", "head", True)
    assert client.post("/api/sensor_module/lights",
                       json={"all": True, "on": False}).status_code == 200
    assert module.calls[-1] == ("lights_all", False)
    assert client.post("/api/sensor_module/lights", json={"dim": 200}).status_code == 200
    assert module.calls[-1] == ("dim", 200)
    bad = client.post("/api/sensor_module/lights", json={"light": "brake", "on": True})
    assert bad.status_code == 400 and "свет" in bad.get_json()["error"]
    assert client.post("/api/sensor_module/lights", json={"dim": 999}).status_code == 400


def test_state_shows_automatic_signals_when_the_safety_thread_runs(kiosk_app):
    """Стоп-сигнал и тревога видны в снимке платы, а не только в журнале."""
    from robot_control.drive_signals import SignalConfig, SignalController

    class Idle:
        def state(self):
            return {"enabled": True, "brakeLight": False, "alert": True, "buzz": True,
                    "distanceM": 0.42, "nearM": 0.5, "reason": "препятствие 0.42 м по курсу",
                    "error": ""}

    module = FakeModule()
    kiosk_app.extensions["rc_sensor_module"] = module
    kiosk_app.extensions["rc_drive_signals"] = Idle()
    try:
        data = kiosk_app.test_client().get("/api/sensor_module").get_json()["data"]
        assert data["driveSignals"]["alert"] is True
        assert data["driveSignals"]["distanceM"] == 0.42
        assert data["heading"] == 123.45          # обычная телеметрия не потерялась
        public = kiosk_app.test_client().get("/api/kiosk_state").get_json()["data"]
        assert public["sensorModule"]["driveSignals"]["brakeLight"] is False
        assert public["signals"]["alert"] is True
    finally:
        kiosk_app.extensions.pop("rc_drive_signals", None)


def test_buzz_endpoint_is_a_plain_check_without_pin(kiosk_app):
    """Кнопка «Проверить сигнал»: короткий тон без PIN и без побочных действий."""
    module = FakeModule()
    kiosk_app.extensions["rc_sensor_module"] = module
    client = kiosk_app.test_client()
    reply = client.post("/api/sensor_module/buzz", json={})
    assert reply.status_code == 200 and reply.get_json()["ok"] is True
    assert module.calls == [("buzz",)]


def test_rfid_reader_can_be_switched_off_and_on_again(kiosk_app):
    """Нагрев RC522: rfid off гасит антенну, rfid on возвращает чтение карт."""
    module = FakeModule()
    kiosk_app.extensions["rc_sensor_module"] = module
    client = kiosk_app.test_client()
    reply = client.post("/api/sensor_module/rfid", json={"on": False})
    assert reply.status_code == 200 and reply.get_json()["ok"] is True
    reply = client.post("/api/sensor_module/rfid", json={"on": True})
    assert reply.status_code == 200, reply.get_json()
    assert module.calls == [("rfid", False), ("rfid", True)]
    # Без поля "on" — только показать состояние, ничего не выключая.
    assert client.post("/api/sensor_module/rfid", json={}).status_code == 200
    assert module.calls[-1] == ("rfid", None)
    assert sm.command_rfid(False) == "rfid off"
    assert sm.command_rfid(True) == "rfid on"
    assert sm.command_rfid(None) == "rfid"


def test_rfid_polling_is_duty_cycled_so_the_coil_cools():
    """Катушку греет время под питанием, а не частота опроса: антенна кратко."""
    text = _text()
    assert int(_const("RFID_POLL_MS")) >= 400
    # Приём обрывается внутренним таймером RC522, а не общим пределом шага.
    assert int(_const("RC_TIMER_RELOAD")) < 700
    restart = text[text.index("void rfidRestart("):text.index("void rfidResetState(")]
    assert "rcAntennaOff();" in restart, "между сеансами антенна обесточена"
    tick = text[text.index("void rfidTick("):text.index("// ================================ команды")]
    assert "rcAntennaOn();" in tick and "RFID_TX_ON_MS" in tick
    # rfid off гасит и передатчик, и приёмник — это и есть проверка нагрева.
    disable = text[text.index("void rfidDisable("):text.index("void rfidDisabledTick(")]
    assert "rcPowerDown();" in disable
    # По умолчанию карты читаются после старта: замок не должен «ослепнуть».
    assert re.search(r"#define\s+SENSOR_RFID_AUTO_ON\s+1\b", text)
    assert "rfidRestart(millis());" in text[text.index("void setup()"):]


def test_strip_mode_endpoint_covers_all_four_modes(kiosk_app):
    """Режимы ленты: 73 диода внизу рамы, подсветка пола без стопов и волна."""
    module = FakeModule()
    kiosk_app.extensions["rc_sensor_module"] = module
    client = kiosk_app.test_client()
    for mode in ("auto", "off", "floor", "wave"):
        reply = client.post("/api/sensor_module/strip", json={"mode": mode})
        assert reply.status_code == 200, mode
        assert module.calls[-1] == ("strip", mode)
    # Регистр не важен, но опечатка — отказ, а не тихое переключение.
    assert client.post("/api/sensor_module/strip", json={"mode": "FLOOR"}).status_code == 200
    assert module.calls[-1] == ("strip", "FLOOR")
    bad = client.post("/api/sensor_module/strip", json={"mode": "rainbow"})
    assert bad.status_code == 400 and "режим ленты" in bad.get_json()["error"]
    assert client.post("/api/sensor_module/strip", json={}).status_code == 400


def test_door_lock_needs_the_case_pin(kiosk_app):
    module = FakeModule()
    kiosk_app.extensions["rc_sensor_module"] = module
    client = kiosk_app.test_client()
    # Без PIN-хранилища открыть дверь нельзя: 403, команда не уходит.
    refused = client.post("/api/sensor_module/lock", json={"open": True})
    assert refused.status_code == 403
    assert not [call for call in module.calls if call[0] == "lock"]

    kiosk_app.extensions["rc_vault"] = FakeVault("1234")
    assert client.post("/api/sensor_module/lock",
                       json={"open": True, "pin": "0000"}).status_code == 403
    ok = client.post("/api/sensor_module/lock", json={"open": True, "pin": "1234", "seconds": 3})
    assert ok.status_code == 200
    assert module.calls[-1] == ("lock", True, 3.0, False)
    # Открыть и держать — тоже по PIN: это то же открытие, только без таймера.
    assert client.post("/api/sensor_module/lock", json={"hold": True}).status_code == 403
    held = client.post("/api/sensor_module/lock", json={"hold": True, "pin": "1234"})
    assert held.status_code == 200
    assert module.calls[-1] == ("lock", True, None, True)
    # Закрытие свободно: замок должен уметь закрыть любой, это безопасное действие.
    assert client.post("/api/sensor_module/lock", json={"open": False}).status_code == 200
    assert module.calls[-1] == ("lock", False, None, False)


def test_cards_change_only_with_pin(kiosk_app):
    module = FakeModule()
    kiosk_app.extensions["rc_sensor_module"] = module
    client = kiosk_app.test_client()
    assert client.post("/api/sensor_module/cards", json={"action": "list"}).status_code == 200
    assert module.calls[-1] == ("card", "list", None, None)

    denied = client.post("/api/sensor_module/cards",
                         json={"action": "add", "uid": "A1B2C3D4"})
    assert denied.status_code == 403

    kiosk_app.extensions["rc_vault"] = FakeVault("1234")
    granted = client.post("/api/sensor_module/cards",
                          json={"action": "add", "uid": "a1b2c3d4", "pin": "1234"})
    assert granted.status_code == 200
    # Без роли — пользователь: прав по умолчанию ровно столько, сколько нужно.
    assert module.calls[-1] == ("card", "add", "a1b2c3d4", None)

    admin = client.post("/api/sensor_module/cards",
                        json={"action": "add", "uid": "11223344", "role": "admin",
                              "pin": "1234"})
    assert admin.status_code == 200
    assert module.calls[-1] == ("card", "add", "11223344", "admin")
    assert client.post("/api/sensor_module/cards",
                       json={"action": "role", "uid": "11223344", "role": "root",
                             "pin": "1234"}).status_code == 400
    assert client.post("/api/sensor_module/cards",
                       json={"action": "add", "uid": "zz", "pin": "1234"}).status_code == 400


def test_cargo_window_needs_the_case_pin(kiosk_app):
    module = FakeModule()
    kiosk_app.extensions["rc_sensor_module"] = module
    client = kiosk_app.test_client()
    # Открыть окно погрузки — это понижение защиты: без PIN нельзя.
    refused = client.post("/api/sensor_module/cargo", json={"kind": "load"})
    assert refused.status_code == 403
    assert not [call for call in module.calls if call[0] == "cargo"]

    kiosk_app.extensions["rc_vault"] = FakeVault("1234")
    granted = client.post("/api/sensor_module/cargo",
                          json={"kind": "load", "minutes": 20, "pin": "1234"})
    assert granted.status_code == 200
    assert module.calls[-1] == ("cargo", "load", 20)
    assert client.post("/api/sensor_module/cargo",
                       json={"kind": "unload", "pin": "1234"}).status_code == 200
    assert module.calls[-1] == ("cargo", "unload", None)
    # Закрыть окно можно без PIN: это возврат к более безопасному состоянию.
    assert client.post("/api/sensor_module/cargo", json={"kind": "end"}).status_code == 200
    assert module.calls[-1] == ("cargo", "end", None)
    assert client.post("/api/sensor_module/cargo",
                       json={"kind": "drive", "pin": "1234"}).status_code == 400


def test_mag_calibration_endpoint(kiosk_app):
    module = FakeModule()
    kiosk_app.extensions["rc_sensor_module"] = module
    client = kiosk_app.test_client()
    assert client.post("/api/sensor_module/mag", json={"action": "start"}).status_code == 200
    assert module.calls[-1] == ("mag", "start")
    assert client.post("/api/sensor_module/mag", json={"action": "spin"}).status_code == 400


def test_commands_without_module_are_refused(kiosk_app):
    client = kiosk_app.test_client()
    response = client.post("/api/sensor_module/lights", json={"light": "head", "on": True})
    assert response.status_code == 503
    assert "не подключён" in response.get_json()["error"]


def test_map_gets_the_compass_next_to_the_lidar_pose(kiosk_app):
    module = FakeModule()
    kiosk_app.extensions["rc_sensor_module"] = module
    payload = kiosk_app.test_client().get("/api/kiosk_map").get_json()
    assert payload["compass"]["heading"] == 123.45
    assert payload["compass"]["ok"] is True


def test_map_without_module_still_works(kiosk_app):
    payload = kiosk_app.test_client().get("/api/kiosk_map").get_json()
    assert "compass" in payload and payload["compass"] is None


def test_motion_does_not_depend_on_the_door_switch(kiosk_app):
    """Концевик информационный — эта плата не вводит запрет движения.

    Состояние D42 отображается отдельно от привода и команд замку.
    """
    class FakeDriveSource:
        name = "master"
        supports_drive = True

        def __init__(self):
            self.commands = []

        def drive(self, percent):
            self.commands.append(percent)
            return {"ok": True, "percent": round(percent)}

    source = FakeDriveSource()
    kiosk_app.extensions["rc_sensor_module"] = FakeModule()
    client = kiosk_app.test_client()
    # В состоянии экрана нет ни отсека, ни запрета движения по нему.
    data = client.get("/api/kiosk_state").get_json()["data"]
    assert "compartment" not in data
    kiosk_app.extensions["rc_slam"].source = source
    header = {"X-Robot-Control": "drive"}

    assert client.post("/api/kiosk_drive", json={"percent": 10}, headers=header).status_code == 200
    assert client.post("/api/kiosk_drive", json={"percent": 15}, headers=header).status_code == 200
    assert source.commands == [10, 15]


def test_public_kiosk_snapshot_does_not_broadcast_card_uids(kiosk_app):
    module, _, _ = make_module()
    module.feed(telemetry(doorclosed=1))
    module.feed(frame("@CARD uid=04010203040506 ok=0 act=deny role=none why=unknown cards=0 t=1"))
    kiosk_app.extensions["rc_sensor_module"] = module
    client = kiosk_app.test_client()
    assert client.get("/api/sensor_module").json["data"]["recentCards"][0]["uid"] == "04010203040506"
    public = client.get("/api/kiosk_state").json["data"]["sensorModule"]
    assert public["doorClosed"] is True and '04010203040506' not in str(public)


# ----------------------------- лента внизу рамы ----------------------------- #
def test_led_strip_is_73_leds_pointing_down():
    """Лента: 73 диода внизу рамы, DIN на D6, число уходит в телеметрию."""
    text = _text()
    # Длина задаётся одной константой: 73 по умолчанию, иначе — флагом сборки.
    assert re.search(r"#define SENSOR_STRIP_LEDS 73", text)
    assert re.search(r"static const uint16_t STRIP_LEDS = SENSOR_STRIP_LEDS;", text)
    assert "static_assert(STRIP_LEDS >= 1 && STRIP_LEDS <= 300" in text
    assert sm.STRIP_LEDS_EXPECTED == 73
    assert "nleds=%u" in text
    # Режимы ленты: без них нельзя включить подсветку пола отдельно от стопов.
    for mode in ("auto", "off", "floor", "wave"):
        assert 'PSTR("%s")' % mode in text, mode
    # Анимация волны вызывается из loop(), а не только из команд.
    loop = text[text.index("void loop()"):]
    assert "stripTick(now);" in loop
    # После сброса лента погашена: 73 диода вниз на 5 В — это заметный ток.
    setup = text[text.index("void setup()"):text.index("void loop()")]
    assert "strip.clear();" in setup


def test_strip_mode_command_is_validated_before_it_reaches_the_board():
    assert sm.command_strip_mode("floor") == "strip floor"
    assert sm.command_strip_mode("WAVE") == "strip wave"
    for bad in ("rainbow", "", None, "auto off"):
        with pytest.raises(ValueError):
            sm.command_strip_mode(bad)


def test_frames_report_the_number_of_leds():
    """nleds разбирается; старая прошивка без поля не ломает кадр."""
    board = sm.parse_telemetry(telemetry(strip=1, nleds=73))
    assert board["stripLeds"] == 73 and board["stripEnabled"] is True
    assert board["stripLeds"] == sm.STRIP_LEDS_EXPECTED
    # Прошивка без счётчика (поле не пришло): кадр читается, число неизвестно.
    legacy = sm.parse_telemetry(telemetry(strip=1))
    assert legacy["stripLeds"] is None and legacy["stripEnabled"] is True


def test_wave_does_not_rewrite_static_frames():
    """show() на 73 диодах глушит прерывания ~2 мс: статичный кадр не перерисовываем."""
    text = _text()
    tick = text[text.index("void stripTick"):]
    tick = tick[:tick.index("\n}\n")]
    assert "stripIsAnimating(mask)" in tick
    assert "effectiveLights()" in tick
    # Стоп и поворотники перебивают волну, иначе они «мигают» под анимацией.
    anim = text[text.index("static bool stripIsAnimating"):]
    anim = anim[:anim.index("\n}\n")]
    assert "LIGHT_STOP | LIGHT_LEFT | LIGHT_RIGHT" in anim


def test_old_orientation_is_not_exposed_as_valid_compass():
    module, _, clock = make_module()
    clock.now = 1
    module.feed(telemetry(fw=5, hdg=9000))
    assert module.state()["ok"]
    assert module.compass()["ok"] is False
    assert module.compass()["heading"] is None


def test_autonomy_rejects_old_or_failed_imu():
    from robot_control.track_autonomy import imu_snapshot
    base = {"ok": True, "stale": False, "pitch": 4, "roll": 1, "protocol": 6}
    assert imu_snapshot(base)["fresh"] is True
    assert imu_snapshot({**base, "protocol": 5})["fresh"] is False
    assert imu_snapshot({**base, "errorsMask": 1})["fresh"] is False


def _wait_for_sensor(predicate, timeout=2.0):
    import time
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.01)
    return bool(predicate())


def test_sensor_reader_heartbeats_beyond_firmware_link_timeout():
    """Виртуальные 30 секунд: сервер поддерживает link и не шлёт другие команды."""
    port = FakeSerial()
    clock = FakeClock()
    module = sm.SensorModule('/dev/ttyACM1', serial_factory=lambda *a, **k: port, clock=clock)
    module.start()
    try:
        assert _wait_for_sensor(lambda: len(port.written) == 1)
        assert port.written == [b'ping\r\n']
        for second in range(3, 31, 3):
            clock.now = second
            assert _wait_for_sensor(lambda: len(port.written) == 1 + second // 3)
        assert set(port.written) == {b'ping\r\n'}
    finally:
        module.stop()
    before = list(port.written)
    clock.now = 100
    assert port.written == before


def test_partial_serial_lines_crc_and_resynchronization():
    port = FakeSerial()
    line = (telemetry(hdg=1234) + '\r\n').encode('ascii')
    port.incoming.extend([line[:12], line[12:-4], line[-4:],
                          b'x' * (sm.MAX_SERIAL_LINE_BYTES + 10), b'junk\n',
                          (telemetry(hdg=2500) + '\r\n').encode('ascii')])
    module = sm.SensorModule('/dev/ttyACM1', serial_factory=lambda *a, **k: port)
    module.start()
    try:
        assert _wait_for_sensor(lambda: module.state()['heading'] == 25.0)
        assert module.state()['badFrames'] == 0
        assert module.state()['frames'] == 2
    finally:
        module.stop()


def test_write_failure_invalidates_recent_telemetry_and_recovers():
    class FailingWrite(FakeSerial):
        def write(self, data):
            raise OSError('кабель отключён')
    broken = FailingWrite()
    module, _, _ = make_module(broken)
    module.feed(telemetry())
    assert module.state()['ok']
    with pytest.raises(OSError):
        module.buzz()
    assert broken.closed
    assert not module.state()['connected'] and not module.state()['ok']
    assert 'кабель отключён' in module.state()['error']
    module.feed(frame('@ACK id=12 cmd=ping ok=1 t=100'))
    assert module.state()['connected'] and not module.state()['ok']
    assert module.state()['stale']  # старые показания не становятся свежими из-за ACK
    module.feed(telemetry(hdg=1200))
    assert module.state()['ok'] and module.state()['error'] is None


def test_ping_ack_confirms_communication_without_flooding_events():
    module, _, _ = make_module()
    module.feed(frame('@ACK id=10 cmd=ping ok=1 t=100'))
    assert module.state()['connected'] and module.state()['connectionSource'] == 'ack'
    assert module.state()['events'] == []
    module.feed(frame('@ACK id=11 cmd=buzz ok=1 t=101'))
    assert len(module.state()['events']) == 1


def test_real_pty_recovers_after_usb_unplug_and_replug(tmp_path):
    """Настоящий pyserial: обрыв PTY и повторное открытие того же by-id пути."""
    import os
    import select
    import time
    pytest.importorskip('serial')
    if not hasattr(os, 'openpty'):
        pytest.skip('нет POSIX PTY')
    first, slave = os.openpty()
    device = tmp_path / 'sensor-by-id'
    device.symlink_to(os.ttyname(slave))
    module = sm.SensorModule(str(device)).start()
    second = None
    try:
        readable, _, _ = select.select([first], [], [], 3)
        assert readable and b'ping\r\n' in os.read(first, 1024)
        line = (telemetry(hdg=1000, link=1) + '\r\n').encode('ascii')
        os.write(first, line[:20])
        time.sleep(0.25)  # реальный таймаут readline, часть строки ещё не кадр
        assert module.state()['frames'] == 0
        os.write(first, line[20:])
        assert _wait_for_sensor(lambda: module.state()['ok'])
        os.close(first)
        first = None
        os.close(slave)
        slave = None
        assert _wait_for_sensor(lambda: not module.state()['connected'])
        second, slave = os.openpty()
        device.unlink()
        device.symlink_to(os.ttyname(slave))
        readable, _, _ = select.select([second], [], [], 4)
        assert readable and b'ping\r\n' in os.read(second, 1024)
        assert not module.state()['ok']  # один открытый порт — ещё не телеметрия
        os.write(second, (telemetry(hdg=2300, link=1) + '\r\n').encode('ascii'))
        assert _wait_for_sensor(lambda: module.state()['ok'] and module.state()['heading'] == 23.0)
    finally:
        module.stop()
        for fd in (first, second, slave):
            if fd is not None:
                os.close(fd)


def test_wrapped_old_and_unsigned_new_compass_are_decoded_correctly():
    for value in (32768, 34000, 35999):
        for encoded in (value, value - 65536):
            decoded = sm.parse_telemetry(telemetry(hdg=encoded))
            assert decoded['headingCd'] == value
            assert decoded['heading'] == value / 100
    for invalid in (-1, -29536, -32769, 36000):
        with pytest.raises(sm.SensorFrameError):
            sm.parse_telemetry(telemetry(hdg=invalid))


def test_sensor_write_has_timeout_and_never_waits_for_flush():
    class Port(FakeSerial):
        def flush(self):
            raise AssertionError('flush может зависнуть при отказе USB')
    port = Port()
    settings = {}
    def factory(*args, **kwargs):
        settings.update(kwargs)
        return port
    module = sm.SensorModule('/dev/ttyACM1', serial_factory=factory)
    module.buzz()
    assert settings['timeout'] == 0.2 and settings['write_timeout'] == 0.5
    assert port.written == [b'buzz\r\n']


def test_ping_ack_does_not_hide_incompatible_telemetry_version():
    module, _, _ = make_module()
    module.feed(telemetry(fw=99))
    assert 'версия протокола 99' in module.state()['error']
    module.feed(frame('@ACK id=12 cmd=ping ok=1 t=100'))
    state = module.state()
    assert state['connected'] and not state['ok']
    assert 'версия протокола 99' in state['error']
    module.feed(telemetry())
    assert module.state()['ok'] and module.state()['error'] is None


def test_stalled_real_sensor_serial_write_times_out_without_locking_status():
    import os
    import time
    serial = pytest.importorskip('serial')
    if not hasattr(os, 'openpty'):
        pytest.skip('requires POSIX PTY')
    master, slave = os.openpty()
    module = sm.SensorModule(os.ttyname(slave))
    try:
        started = time.monotonic()
        with pytest.raises(serial.SerialTimeoutException):
            for _ in range(1000):
                module.send('x' * 128)
        assert time.monotonic() - started < 5
        assert not module.state()['connected']
        assert module.state()['error']
    finally:
        module.stop()
        os.close(slave)
        os.close(master)
