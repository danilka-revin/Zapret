"""Связь компьютера с двухканальными модулями fw33 (передний и задний).

Прошивка одна — ``firmware/motor_dual_module/motor_dual_module.ino``; тип платы
задаёт ``MODULE_TYPE``, а готовые ``motor_dual_FRONT.ino`` / ``motor_dual_REAR.ino``
собирает ``scripts/sync_firmware_desktop.sh``. Здесь проверяется именно то, что
должно совпасть между Arduino и компьютером:

* передний модуль называет свои колёса FL+FR, задний — RL+RR (иначе сервер
  ловит «Два порта сообщают FL»);
* кадры ``@TLM`` и ``@F`` проходят через настоящие парсеры backend с CRC16;
* сервер слал ``e1`` при открытии порта, иначе прошивка отвечает
  «Сначала e1» и «Режим энкодера» из UI не включается никогда;
* MasterSource поднимает оба порта и маршрутизирует ``w FL`` только в FL.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SIM_DIR = ROOT / "tests" / "firmware_sim"
MODULE_IDS = ("FL", "FR", "RL", "RR")


def _compiler():
    return shutil.which(os.environ.get("CXX", "g++")) or shutil.which("clang++")


@pytest.fixture(scope="module")
def dual_simulator(tmp_path_factory):
    compiler = _compiler()
    if not compiler:
        pytest.skip("нет g++/clang++ — симуляция двойного модуля пропущена")
    binary = tmp_path_factory.mktemp("dual-firmware-sim") / "sim_dual"
    result = subprocess.run(
        [compiler, "-std=c++17", "-O1", "-w", "-I", str(SIM_DIR / "stubs"),
         str(SIM_DIR / "sim_dual.cpp"), "-o", str(binary)],
        capture_output=True, text=True, timeout=300,
    )
    assert result.returncode == 0, result.stderr[-4000:]
    return binary


def test_setup_io_loops_use_array_element_counts():
    """sizeof(array) is bytes on Mega: byte-count loops run off the pin arrays."""
    source = (ROOT / "firmware" / "motor_dual_module" / "motor_dual_module.ino").read_text()
    assert "i<sizeof(outs) / sizeof(outs[0])" in source
    assert "i<sizeof(ins) / sizeof(ins[0])" in source
    assert "i<sizeof(outs);" not in source
    assert "i<sizeof(ins);" not in source


def test_dual_module_names_roles_and_commands(dual_simulator):
    """Симулятор обеих плат: роль, имена колёс, e/em/eh, zq-ACK и адресное w."""
    result = subprocess.run([str(dual_simulator), "check"],
                            capture_output=True, text=True, timeout=300)
    report = result.stdout + "\n" + result.stderr
    assert result.returncode == 0, report


def test_dual_frames_are_accepted_by_the_backend(dual_simulator):
    """Ни один кадр обеих плат не отбрасывается парсерами сервера."""
    from robot_control import slam

    backend = slam.load_backend()
    result = subprocess.run([str(dual_simulator), "tlm"],
                            capture_output=True, text=True, timeout=120)
    assert result.returncode == 0, result.stderr
    lines = [line for line in result.stdout.splitlines()
             if line.startswith(("@F ", "@TLM "))]
    assert lines, "симулятор не выдал ни одного кадра"

    parsed = [(line, backend.parse_master_line(line)) for line in lines]
    rejected = [line for line, frame in parsed if frame is None]
    assert not rejected, rejected[:5]

    full = {frame["mod"]: frame for line, frame in parsed if line.startswith("@TLM ")}
    assert set(full) == set(MODULE_IDS), full.keys()
    for module, frame in full.items():
        assert frame["firmware"] == 33, (module, frame)
        # Режим доводки включён командой em 1 — кадр обязан это показывать,
        # иначе set_enc_hold отвечает enc_mode_off и экран не включит удержание.
        assert frame["encMode"] is True, (module, frame)
        assert frame["enc"] is False, (module, frame)   # ноль энкодера ещё не задан
        assert frame["home"] == "none", (module, frame)

    fast = [backend.parse_fast_wheel_line(line) for line, _ in parsed
            if line.startswith("@F ")]
    assert fast and all(frame is not None for frame in fast)
    assert {frame["mod"] for frame in fast} == set(MODULE_IDS)
    assert all(frame["encMode"] is True for frame in fast)


@pytest.mark.skipif(os.name != "posix", reason="для интеграции нужны POSIX псевдотерминалы")
def test_backend_links_both_dual_modules_over_serial(dual_simulator, tmp_path):
    """Два USB-модуля за псевдотерминалами: опознание, e1, em/eh и адресное w."""
    from robot_control import slam

    backend = slam.load_backend()
    base = tmp_path / "dual"
    process = subprocess.Popen([str(dual_simulator), "pty", str(base)],
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                               text=True)
    source = None

    def wait_for(predicate, timeout=30):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate():
                return True
            time.sleep(0.05)
        return bool(predicate())

    try:
        ports = [f"{base}-FRONT", f"{base}-REAR"]
        assert wait_for(lambda: all(Path(port).exists() for port in ports)), (
            process.stderr.read() if process.poll() is not None else "нет pty")
        source = backend.MasterSource(auto_discovery=True,
                                      port_provider=lambda: list(ports),
                                      blocked_ports=lambda: set(),
                                      # Автопоиск без общего замка USB запрещён:
                                      # даже неудачный open дергает DTR чужого
                                      # устройства. В тесте замок тривиальный.
                                      claim=lambda port: object(),
                                      release=lambda token: None)
        try:
            def motors():
                return {m["id"]: m for m in source.read()["motors"]}

            assert wait_for(lambda: all(motors()[mid]["online"] for mid in MODULE_IDS)), \
                {mid: motors()[mid]["online"] for mid in MODULE_IDS}
            assert not source.identity_fault, source.identity_fault
            assert source.serial_ready.is_set()
            for module in MODULE_IDS:
                assert source.frames[module][0]["firmware"] == 33, \
                    (module, source.frames[module][0])

            # Режим энкодера: сервер при открытии порта шлёт e1, иначе
            # прошивка отвечает «Сначала e1» и em 1 не применяется.
            assert source.set_enc_mode("on")["ok"]
            assert wait_for(lambda: all(source.frames[m][0].get("encMode")
                                        for m in MODULE_IDS)), \
                {m: source.frames[m][0].get("encMode") for m in MODULE_IDS}
            hold = source.set_enc_hold("on")
            assert hold.get("reason") != "enc_mode_off", hold
            assert source.set_enc_mode("off")["ok"]
            assert wait_for(lambda: not any(source.frames[m][0].get("encMode")
                                            for m in MODULE_IDS)), \
                {m: source.frames[m][0].get("encMode") for m in MODULE_IDS}

            # Адресное руление уходит только своему колесу: FL получает цель,
            # соседи на том же модуле и на заднем модуле остаются в нуле.
            source.commands.put_nowait(b"w FL 12.5\n")
            assert wait_for(lambda: abs((source.frames["FL"][0].get("tgt") or 0) - 12.5) < 0.01), \
                source.frames["FL"][0]
            for other in ("FR", "RL", "RR"):
                assert (source.frames[other][0].get("tgt") or 0) == 0.0, \
                    (other, source.frames[other][0])
        finally:
            source._stop = True
            source._dispatch_wakeup.set()
    finally:
        process.terminate()
        process.communicate(timeout=10)
