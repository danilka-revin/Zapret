"""Автозапуск приложения: по умолчанию его нет, а включённый — выключается скриптом.

Проверяем поведение, из-за которого робот «сам поднимал» пульт и экран:
`install_ubuntu.sh` больше не включает автозапуск без флага, `make_shortcut.sh`
по умолчанию не ставит ярлык в автозапуск сеанса, а `scripts/autostart.sh` умеет
показать, выключить и вернуть автозапуск (службы systemd, ярлык сеанса,
автоподъём точки доступа Wi-Fi). `autostart.sh off` = «выключить всё»: он ещё
и останавливает запущенное (через `scripts/stop.sh`), а `--keep-running`
выключает только автозапуск. `scripts/stop.sh` останавливает и серверы по
pid-файлам, и службы, и окно киоск-браузера.
"""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

SCRIPTS = Path(__file__).resolve().parent.parent / "scripts"

FAKE_SYSTEMCTL = """#!/usr/bin/env bash
printf '%s\\n' "$*" >> "$FAKE_LOG"
case "$1" in
  list-unit-files) exit 0 ;;
  cat)             exit 0 ;;
  is-enabled)      echo "${FAKE_UNIT_ENABLED:-disabled}"; exit 0 ;;
  is-active)       echo "${FAKE_UNIT_ACTIVE:-inactive}"; exit 0 ;;
  disable|enable)  exit 0 ;;
esac
exit 0
"""

FAKE_NMCLI = """#!/usr/bin/env bash
printf '%s\\n' "$*" >> "$FAKE_LOG"
if [[ "$*" == *"-g"* ]]; then
  echo "${FAKE_AP_AUTOCONNECT:-no}"; exit 0
fi
if [[ "$*" == *"connection show"* ]]; then
  echo "robot-ap"; exit 0
fi
exit 0
"""

FAKE_SUDO = """#!/usr/bin/env bash
exec "$@"
"""


@pytest.fixture
def fake_host(tmp_path, monkeypatch):
    """Фальшивый «робот»: HOME во временной папке и подменённые systemctl/nmcli."""
    home = tmp_path / "home"
    home.mkdir()
    shims = tmp_path / "bin"
    shims.mkdir()
    for name, body in (("systemctl", FAKE_SYSTEMCTL), ("nmcli", FAKE_NMCLI), ("sudo", FAKE_SUDO)):
        path = shims / name
        path.write_text(body, encoding="utf-8")
        path.chmod(0o755)
    log = tmp_path / "calls.log"
    log.write_text("", encoding="utf-8")

    monkeypatch.setenv("HOME", str(home))
    monkeypatch.setenv("PATH", "%s%s%s" % (shims, os.pathsep, os.environ.get("PATH", "")))
    monkeypatch.setenv("FAKE_LOG", str(log))
    monkeypatch.setenv("RC_VAR_DIR", str(tmp_path / "var"))
    monkeypatch.delenv("DISPLAY", raising=False)

    class Host:
        root = home
        calls = log

    return Host


def run(name: str, *args: str) -> subprocess.CompletedProcess:
    return subprocess.run(
        ["bash", str(SCRIPTS / name), *args],
        capture_output=True,
        text=True,
        check=False,
    )


def autostart_file(home: Path) -> Path:
    return home / ".config" / "autostart" / "robot-control.desktop"


# --------------------------------------------------------------- файлы скриптов --- #


@pytest.mark.parametrize("name", ["autostart.sh", "make_shortcut.sh", "install_ubuntu.sh", "start_robot.sh",
                                  "sync_firmware_desktop.sh", "start_desktop.sh"])
def test_script_is_in_place_and_runs(name):
    path = SCRIPTS / name
    assert path.is_file(), name
    assert os.access(path, os.X_OK), "%s должен быть исполняемым" % name
    syntax = subprocess.run(["bash", "-n", str(path)], capture_output=True, text=True, check=False)
    assert syntax.returncode == 0, syntax.stderr


def test_start_robot_is_single_supervisor_and_checks_dependencies_once():
    """Единый запуск проверяет зависимости один раз и владеет двумя дочерними процессами."""
    supervisor = (SCRIPTS / "start_robot.sh").read_text(encoding="utf-8")
    assert "./scripts/ensure_deps.sh" in supervisor
    assert 'export RC_SKIP_DEPS=1' in supervisor
    assert "./scripts/start.sh &" in supervisor
    assert "./scripts/kiosk.sh &" in supervisor
    assert "flock -n 9" in supervisor
    assert "wait -n" in supervisor
    for helper in ("start.sh", "kiosk.sh"):
        text = (SCRIPTS / helper).read_text(encoding="utf-8")
        assert '"${RC_SKIP_DEPS:-0}" != "1"' in text


# ----------------------------------------------------------------- автозапуск off --- #


def test_autostart_off_disables_services_session_entry_and_access_point(fake_host):
    """`autostart.sh off` убирает все места, из которых приложение стартовало само."""
    entry = autostart_file(fake_host.root)
    entry.parent.mkdir(parents=True)
    entry.write_text("[Desktop Entry]\nName=Экран робота (киоск)\n", encoding="utf-8")

    result = run("autostart.sh", "off")
    assert result.returncode == 0, result.stderr

    calls = fake_host.calls.read_text(encoding="utf-8")
    assert "disable --now robot-control.service" in calls
    assert "disable --now robot-kiosk.service" in calls
    # Драйвер лидара ROS 2 держит USB-порт: он тоже должен гаснуть вместе с
    # приложениями, иначе следующий запуск остаётся без скана.
    assert "disable --now robot-lidar.service" in calls
    assert "connection.autoconnect no" in calls
    assert not entry.exists(), "ярлык автозапуска сеанса должен быть удалён"
    assert "вручную" in result.stdout


def test_autostart_status_shows_what_starts_itself(fake_host, monkeypatch):
    """`status` отвечает на вопрос «что поднимается само» без запуска служб."""
    monkeypatch.setenv("FAKE_UNIT_ENABLED", "enabled")
    monkeypatch.setenv("FAKE_UNIT_ACTIVE", "active")
    monkeypatch.setenv("FAKE_AP_AUTOCONNECT", "yes")
    entry = autostart_file(fake_host.root)
    entry.parent.mkdir(parents=True)
    entry.write_text("[Desktop Entry]\nName=Экран робота (киоск)\n", encoding="utf-8")

    result = run("autostart.sh", "status")
    assert result.returncode == 0, result.stderr
    out = result.stdout
    # Предварительная подготовка ROS 2, пульт, бортовой экран, Kinect и лидар.
    # Установленные systemd-службы попадают в список, если фиктивный systemctl
    # отвечает «установлена» на запрос cat.
    assert out.count("автозапуск ВКЛЮЧЁН") == 5
    assert "Kinect" in out and "лидар ROS 2" in out
    assert "ВКЛЮЧЁН" in out and str(entry) in out
    assert "автоподъём ВКЛЮЧЁН" in out
    assert "autostart.sh off" in out


def test_autostart_status_is_quiet_when_nothing_is_enabled(fake_host):
    result = run("autostart.sh", "status")
    assert result.returncode == 0, result.stderr
    assert "само ничего не запускается" in result.stdout
    assert "./scripts/start_robot.sh" in result.stdout
    assert "./scripts/stop.sh" in result.stdout


def test_autostart_rejects_unknown_action(fake_host):
    result = run("autostart.sh", "ол-инклюд")
    assert result.returncode != 0
    assert "неизвестное действие" in result.stderr


def test_autostart_on_enables_services_and_session_entry(fake_host):
    result = run("autostart.sh", "on")
    assert result.returncode == 0, result.stderr
    calls = fake_host.calls.read_text(encoding="utf-8")
    assert "enable --now robot-control.service" in calls
    assert "enable --now robot-kiosk.service" in calls
    assert autostart_file(fake_host.root).is_file(), "ярлык автозапуска сеанса должен появиться"


def spawn_fake_server(var_dir: Path, *, name: str = "run.pid") -> subprocess.Popen:
    """Запускает «сервер» (долгоживущий процесс) и кладёт его pid в var/, как start.sh."""
    process = subprocess.Popen(["sleep", "60"], start_new_session=True)
    var_dir.mkdir(parents=True, exist_ok=True)
    (var_dir / name).write_text("%d\n" % process.pid, encoding="utf-8")
    return process


def alive(process: subprocess.Popen) -> bool:
    return process.poll() is None


def wait_dead(process: subprocess.Popen, timeout: float = 5.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if process.poll() is not None:
            return True
        time.sleep(0.05)
    return False


def test_autostart_off_stops_what_is_running(fake_host, tmp_path):
    """`off` без флагов = выключить всё: и автозапуск, и то, что запущено сейчас."""
    var_dir = tmp_path / "var"
    server = spawn_fake_server(var_dir)
    try:
        result = run("autostart.sh", "off")
        assert result.returncode == 0, result.stderr
        assert wait_dead(server), "запущенный сервер должен быть остановлен"
        assert not (var_dir / "run.pid").exists(), "pid-файл должен быть убран"
        assert "останавливаю то, что запущено сейчас" in result.stdout
    finally:
        if alive(server):
            server.kill()
            server.wait(timeout=5)


def test_autostart_off_keep_running_only_disables(fake_host, tmp_path):
    """`off --keep-running` выключает автозапуск, но не глушит запущенное."""
    var_dir = tmp_path / "var"
    server = spawn_fake_server(var_dir)
    try:
        result = run("autostart.sh", "off", "--keep-running")
        assert result.returncode == 0, result.stderr
        assert alive(server), "с --keep-running работающий сервер остаётся"
        assert (var_dir / "run.pid").exists()
        assert "запущенное не трогаю" in result.stdout
        calls = fake_host.calls.read_text(encoding="utf-8")
        assert "disable robot-control.service" in calls
        assert "disable --now robot-control.service" not in calls
    finally:
        server.kill()
        server.wait(timeout=5)


def test_autostart_off_rejects_unknown_flag(fake_host):
    result = run("autostart.sh", "off", "--не-флаг")
    assert result.returncode != 0
    assert "неизвестный аргумент" in result.stderr


def test_stop_sh_stops_servers_from_pid_files(fake_host, tmp_path):
    """stop.sh гасит и пульт, и экран по pid-файлам, и убирает сами файлы."""
    var_dir = tmp_path / "var"
    control = spawn_fake_server(var_dir, name="run.pid")
    kiosk = spawn_fake_server(var_dir, name="kiosk.pid")
    try:
        result = run("stop.sh", "--servers")
        assert result.returncode == 0, result.stderr
        assert wait_dead(control) and wait_dead(kiosk)
        assert not any(var_dir.iterdir()), "pid-файлы должны быть удалены"
        assert "Всё остановлено" in result.stdout
        # --servers не трогает службы: ими занимается autostart.sh off
        assert "systemctl" not in fake_host.calls.read_text(encoding="utf-8")
    finally:
        for process in (control, kiosk):
            if alive(process):
                process.kill()
                process.wait(timeout=5)


def test_stop_sh_stops_screen_watchdog(fake_host, tmp_path):
    """Сторож экрана гасится вместе с серверами: иначе он открывает окно снова.

    Когда сервер 8090 поднимает не ``kiosk.sh`` (служба robot-kiosk или прошлый
    запуск), процесс с окном на мониторе живёт отдельно и pid-файла сервера не
    имеет — stop.sh его не видел, и экран возвращался на остановленном роботе.
    """
    var_dir = tmp_path / "var"
    kiosk = spawn_fake_server(var_dir, name="kiosk.pid")
    watcher = spawn_fake_server(var_dir, name="kiosk-display-8090.pid")
    try:
        result = run("stop.sh", "--servers")
        assert result.returncode == 0, result.stderr
        assert wait_dead(kiosk), "сервер экрана не остановлен"
        assert wait_dead(watcher), "сторож экрана пережил остановку"
        assert not any(var_dir.iterdir()), "pid-файлы должны быть удалены"
        assert "сторож экрана робота" in result.stdout
        assert "Всё остановлено" in result.stdout
    finally:
        for process in (kiosk, watcher):
            if alive(process):
                process.kill()
                process.wait(timeout=5)


def test_stop_sh_reports_nothing_running(fake_host):
    result = run("stop.sh")
    assert result.returncode == 0, result.stderr
    assert "Запущенного приложения не найдено" in result.stdout
    assert "autostart.sh" in result.stdout


def test_stop_sh_help_explains_autostart_separation(fake_host):
    result = run("stop.sh", "--help")
    assert result.returncode == 0, result.stderr
    assert "autostart.sh off" in result.stdout


# ------------------------------------------------------------- ярлыки на рабочем столе --- #


def test_make_shortcut_creates_one_desktop_launcher_without_autostart(fake_host):
    """Создаётся один общий ярлык, а не отдельные значки пульта и киоска."""
    result = run("make_shortcut.sh")
    assert result.returncode == 0, result.stderr
    desktop = fake_host.root / "Desktop"
    entries = sorted(desktop.glob("*.desktop"))
    assert len(entries) == 1
    assert entries[0].name == "robot-control.desktop"
    content = entries[0].read_text(encoding="utf-8")
    assert 'Name=Запустить робот' in content
    assert 'start_desktop.sh' in content
    assert not (fake_host.root / ".local" / "share" / "applications" / "robot-console.desktop").exists()
    assert not autostart_file(fake_host.root).exists()
    assert "Автозапуск выключен" in result.stdout


def test_make_shortcut_removes_old_autostart_entry(fake_host):
    """Обновление кода не должно оставлять на роботе старый автозапуск."""
    entry = autostart_file(fake_host.root)
    entry.parent.mkdir(parents=True)
    entry.write_text("[Desktop Entry]\nName=Экран робота (киоск)\n", encoding="utf-8")

    result = run("make_shortcut.sh")
    assert result.returncode == 0, result.stderr
    assert not entry.exists()
    assert "Автозапуск выключен" in result.stdout


def test_make_shortcut_autostart_only_on_request(fake_host):
    result = run("make_shortcut.sh", "--autostart")
    assert result.returncode == 0, result.stderr
    content = autostart_file(fake_host.root).read_text(encoding="utf-8")
    assert "X-GNOME-Autostart-enabled=true" in content
    assert "Terminal=false" in content

    result = run("make_shortcut.sh", "--no-autostart")
    assert result.returncode == 0, result.stderr
    assert not autostart_file(fake_host.root).exists()


# ------------------------------------------------- прошивки на рабочем столе --- #

FIRMWARE = Path(__file__).resolve().parent.parent / "firmware"


def desktop_firmware(home: Path) -> tuple[Path, Path]:
    desktop = home / "Desktop"
    return desktop / "motor_dual_module.ino", desktop / "motor_dual_FRONT.ino"


def test_sync_firmware_desktop_copies_wheel_template(fake_host):
    """На рабочем столе шаблон прошивки — байт в байт как в репозитории."""
    result = run("sync_firmware_desktop.sh")
    assert result.returncode == 0, result.stderr
    template, front = desktop_firmware(fake_host.root)
    assert template.read_bytes() == (FIRMWARE / "motor_dual_module" / "motor_dual_module.ino").read_bytes()
    assert "двухканальный модуль" in result.stdout


def test_sync_firmware_desktop_writes_firmware_per_wheel(fake_host):
    """Две готовые прошивки: роль модуля вписана, перепутать платы нельзя.

    Один и тот же motor_dual_module.ino на обоих модулях — оба называли бы
    себя одинаково, и сервер увидел бы две одинаковые прошивки. Поэтому рядом
    кладутся motor_dual_FRONT/REAR.ino с вписанным MODULE_TYPE: каждый модуль
    получает прошивку СВОИХ двух колёс.
    """
    result = run("sync_firmware_desktop.sh")
    assert result.returncode == 0, result.stderr
    desktop = fake_host.root / "Desktop"
    source = (FIRMWARE / "motor_dual_module" / "motor_dual_module.ino").read_text(encoding="utf-8")
    for mtype in ("FRONT", "REAR"):
        text = (desktop / ("motor_dual_%s.ino" % mtype)).read_text(encoding="utf-8")
        assert "#define MODULE_TYPE %s" % mtype in text
        # Всё остальное — байт в байт исходник из firmware/.
        assert text == source.replace("#define MODULE_TYPE FRONT",
                                      "#define MODULE_TYPE %s" % mtype)
    assert "Передний модуль" in result.stdout and "Задний модуль" in result.stdout


def test_sync_firmware_desktop_copies_sensor_module(fake_host):
    """Прошивка модуля датчиков лежит на рабочем столе рядом с прошивками колёс.

    У модуля датчиков (свет, замок, карты, компас) своя плата и своя прошивка.
    Раньше на рабочий стол попадали только колёса, и прошить модуль с робота
    было нечем: файл приходилось искать в репозитории. Ответ «прошивка не
    появляется вместе с остальными» — ровно про это.
    """
    result = run("sync_firmware_desktop.sh")
    assert result.returncode == 0, result.stderr
    desktop = fake_host.root / "Desktop"
    module = desktop / "sensor_module.ino"
    assert module.is_file(), "нет прошивки модуля датчиков на рабочем столе"
    assert module.read_bytes() == (FIRMWARE / "sensor_module" / "sensor_module.ino").read_bytes()
    assert "модуль датчиков" in result.stdout
    # Модули колёс при этом на месте — ничего не потеряли.
    for mtype in ("FRONT", "REAR"):
        assert (desktop / ("motor_dual_%s.ino" % mtype)).is_file()


def test_sync_firmware_desktop_refreshes_sensor_module_only_when_changed(fake_host):
    """Старая копия прошивки модуля заменяется, актуальная — не трогается."""
    assert run("sync_firmware_desktop.sh").returncode == 0
    desktop = fake_host.root / "Desktop"
    module = desktop / "sensor_module.ino"
    fresh_mtime = module.stat().st_mtime_ns

    assert run("sync_firmware_desktop.sh").returncode == 0
    assert module.stat().st_mtime_ns == fresh_mtime, "актуальный файл переписывать незачем"

    module.write_text("// старая версия прошивки модуля датчиков\n", encoding="utf-8")
    assert run("sync_firmware_desktop.sh").returncode == 0
    assert module.read_bytes() == (FIRMWARE / "sensor_module" / "sensor_module.ino").read_bytes()


def test_sync_firmware_desktop_refreshes_after_update_and_keeps_fresh(fake_host):
    """Новая версия прошивки заменяет копию; актуальная копия не переписывается."""
    assert run("sync_firmware_desktop.sh").returncode == 0
    template, front = desktop_firmware(fake_host.root)
    template_mtime = template.stat().st_mtime_ns

    # «Обновилась версия»: копия прошивки на рабочем столе теперь старая.
    front.write_text("// старая версия прошивки\n", encoding="utf-8")
    result = run("sync_firmware_desktop.sh")
    assert result.returncode == 0, result.stderr
    source = (FIRMWARE / "motor_dual_module" / "motor_dual_module.ino").read_text(encoding="utf-8")
    # FRONT — роль по умолчанию: копия байт в байт совпадает с шаблоном.
    assert front.read_bytes() == source.replace('#define MODULE_TYPE "REAR"',
                                                '#define MODULE_TYPE "FRONT"').encode("utf-8")
    # Шаблон не менялся — его файл не трогаем (даже время изменения то же).
    assert template.stat().st_mtime_ns == template_mtime


def test_sync_firmware_removes_stale_i2c_firmware(fake_host):
    """Старые прошивки «мастер + слейвы» с рабочего стола убираются, а не копятся.

    После перехода на два USB-порта модулей файлы motor_master/motor_node остались
    бы на столе рядом с новыми и путали: их нельзя прошивать в колёса.
    """
    desktop = fake_host.root / "Desktop"
    desktop.mkdir()
    (desktop / "motor_master.ino").write_text("// I2C мастер\n", encoding="utf-8")
    (desktop / "motor_node_RR.ino").write_text("// I2C слейв\n", encoding="utf-8")

    result = run("sync_firmware_desktop.sh")
    assert result.returncode == 0, result.stderr
    assert not (desktop / "motor_master.ino").exists()
    assert not (desktop / "motor_node_RR.ino").exists()
    assert "убрана устаревшая прошивка" in result.stdout
    # Новые прошивки на месте.
    assert (desktop / "motor_dual_module.ino").is_file()
    assert (desktop / "motor_dual_REAR.ino").is_file()


def test_sync_firmware_finds_desktop_next_to_launcher(fake_host):
    """Стол ищется рядом с ярлыком: в других локалях это не ~/Desktop.

    На русской/норвежской Ubuntu рабочий стол — «Рабочий стол» или
    Skrivebord. Файлы обязаны лечь туда, где уже стоит ярлык «Запустить
    робот», — иначе «прошивка не появляется на рабочем столе».
    """
    desktop = fake_host.root / "Рабочий стол"
    desktop.mkdir()
    (desktop / "robot-control.desktop").write_text("[Desktop Entry]\n", encoding="utf-8")

    result = run("sync_firmware_desktop.sh")
    assert result.returncode == 0, result.stderr
    assert (desktop / "motor_dual_module.ino").is_file(), "прошивки должны лежать рядом с ярлыком"
    assert (desktop / "motor_dual_FRONT.ino").is_file()
    assert not (fake_host.root / "Desktop").exists(), "в ~/Desktop ничего класть не нужно"


def test_sync_firmware_never_writes_into_home(fake_host):
    """xdg-user-dir отдаёт $HOME при не настроенном каталоге — туда класть нельзя.

    Именно так файлы «не появлялись на рабочем столе»: скрипт считал $HOME
    рабочим столом. Результат должен попасть в настоящий каталог стола.
    """
    bin_dir = fake_host.root.parent / "bin"
    shim = bin_dir / "xdg-user-dir"
    shim.write_text("#!/usr/bin/env bash\necho \"$HOME\"\n", encoding="utf-8")
    shim.chmod(0o755)
    desktop = fake_host.root / "Desktop"
    desktop.mkdir()

    result = run("sync_firmware_desktop.sh")
    assert result.returncode == 0, result.stderr
    assert not (fake_host.root / "motor_dual_module.ino").exists(), "$HOME — не рабочий стол"
    assert (desktop / "motor_dual_module.ino").is_file()


def test_desktop_launch_syncs_firmware(fake_host):
    """Запуск через ярлык и создание ярлыка обновляют прошивки на рабочем столе."""
    launcher = (SCRIPTS / "start_desktop.sh").read_text(encoding="utf-8")
    assert "sync_firmware_desktop.sh" in launcher
    assert launcher.index("sync_firmware_desktop.sh") < launcher.index("start_robot.sh")
    shortcut = (SCRIPTS / "make_shortcut.sh").read_text(encoding="utf-8")
    assert "sync_firmware_desktop.sh" in shortcut

    result = run("make_shortcut.sh")
    assert result.returncode == 0, result.stderr
    master, node = desktop_firmware(fake_host.root)
    assert master.is_file() and node.is_file(), "прошивки должны лежать рядом с ярлыком"


# ---------------------------------------------------------------- установка --- #


def test_install_does_not_enable_autostart_without_flag():
    """Автозапуск ставится только с флагом --autostart, а не «за компанию»."""
    text = (SCRIPTS / "install_ubuntu.sh").read_text(encoding="utf-8")
    assert "--autostart" in text
    assert "if [[ $AUTOSTART -eq 1 ]]; then" in text
    # без флага приложение поднимается в текущем окне терминала
    assert "if [[ $RUN -eq 1 ]]; then" in text
    assert "exec ./scripts/start_robot.sh" in text
    # точка доступа поднимается без автоподъёма при загрузке
    assert "./scripts/setup_ap.sh --autostart" in text


def test_install_help_explains_manual_start():
    result = run("install_ubuntu.sh", "--help")
    assert result.returncode == 0, result.stderr
    assert "Автозапуск при загрузке по умолчанию выключен" in result.stdout
    assert "--autostart" in result.stdout


def test_install_rejects_unknown_flag():
    result = run("install_ubuntu.sh", "--автозапуск")
    assert result.returncode != 0
    assert "неизвестный аргумент" in result.stderr


def test_kinect_publisher_autostart_is_wired_and_never_fakes_depth():
    """Публикатор поднимается сам, но без драйвера не шлёт демо-кадр."""
    wrapper = SCRIPTS / "kinect_depth.sh"
    assert wrapper.is_file() and os.access(wrapper, os.X_OK)
    syntax = subprocess.run(["bash", "-n", str(wrapper)], capture_output=True,
                            text=True, check=False)
    assert syntax.returncode == 0, syntax.stderr
    body = wrapper.read_text(encoding="utf-8")
    assert "--list-backends" in body and "--source auto" in body
    assert "--source demo" not in body and "--allow-demo" not in body
    assert "--foreground" in body and "kinect-depth.pid" in body
    # Диагностика показывает все бэкенды, даже когда ни один не установлен.
    probe = subprocess.run(["bash", str(wrapper), "--list-backends"],
                           cwd=SCRIPTS.parent, capture_output=True, text=True,
                           check=False)
    assert probe.returncode == 0, probe.stderr
    assert "installed" in probe.stdout and "missing" in probe.stdout

    start = (SCRIPTS / "start_robot.sh").read_text(encoding="utf-8")
    assert "Kinect: запуск и повторные попытки" in start
    assert "RC_KINECT_PUBLISHER_AUTOSTART" in start
    stop = (SCRIPTS / "stop.sh").read_text(encoding="utf-8")
    assert "kinect-depth.pid" in stop and "robot-kinect-depth" in stop
    unit = (SCRIPTS / "robot-kinect-depth.service").read_text(encoding="utf-8")
    assert "kinect_depth.sh --foreground" in unit and "After=robot-kiosk.service" in unit
    install = (SCRIPTS / "install_ubuntu.sh").read_text(encoding="utf-8")
    assert "robot-kinect-depth" in install
    autostart = (SCRIPTS / "autostart.sh").read_text(encoding="utf-8")
    assert "robot-kinect-depth.service" in autostart


if __name__ == "__main__":  # pragma: no cover — ручной запуск
    sys.exit(pytest.main([__file__, "-q"]))


# ---------------------------------------- пароль администратора без терминала --- #


def test_askpass_gui_is_silent_without_a_graphical_session(fake_host):
    """Без окна скрипт не выдумывает пароль: код 1, вывод пустой."""
    result = run("askpass_gui.sh")
    assert result.returncode == 1
    assert result.stdout.strip() == ""


def test_askpass_gui_prints_the_password_from_the_window(fake_host, tmp_path, monkeypatch):
    """Пароль спрашивает окно системы — оператор ничего не печатает в терминале."""
    shims = tmp_path / "gui-bin"
    shims.mkdir()
    zenity = shims / "zenity"
    zenity.write_text("#!/usr/bin/env bash\necho robot-pass\n", encoding="utf-8")
    zenity.chmod(0o755)
    monkeypatch.setenv("DISPLAY", ":0")
    monkeypatch.setenv("PATH", "%s%s%s" % (shims, os.pathsep, os.environ.get("PATH", "")))

    result = run("askpass_gui.sh")
    assert result.returncode == 0, result.stderr
    assert result.stdout.strip() == "robot-pass"


def test_ros2_setup_asks_the_password_in_a_window_when_there_is_no_terminal():
    """Установка ROS 2 идёт из приложения: sudo спрашивает пароль окном, не консолью."""
    script = (SCRIPTS / "ros2_setup.sh").read_text(encoding="utf-8")
    assert "scripts/askpass_gui.sh" in script
    assert "SUDO_ASKPASS" in script
    assert "ask-gui" in script
