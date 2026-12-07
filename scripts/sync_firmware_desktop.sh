#!/usr/bin/env bash
# Кладёт на рабочий стол актуальные прошивки Arduino: двухканальные модули
# (Передний/Задний) и прошивку модуля датчиков (свет, замок двери, карты, компас).
#
# Запускается сам при каждом старте через ярлык «Запустить робот»
# (scripts/start_desktop.sh), при создании ярлыка (scripts/make_shortcut.sh),
# при общем запуске робота (scripts/start_robot.sh) и после кнопки «Обновить с
# GitHub» (robot_control/updater.py), поэтому на рабочем столе всегда лежат
# те же файлы, что и в firmware/ репозитория.
# Копии зеркальные: правки на рабочем столе при следующем запуске заменятся
# версией из репозитория — исходник правится в firmware/motor_dual_module.
#
# Новая схема: ДВЕ платы Mega 2560 (Передний модуль FL+FR, Задний RL+RR) вместо
# четырёх отдельных плат по одному колесу. Готовые файлы motor_dual_FRONT.ino и
# motor_dual_REAR.ino отличаются одной строкой MODULE_TYPE — их нельзя перепутать.
# Старые файлы прошивок по одному колесу (motor_wheel_FL/FR/RL/RR.ino) убираем
# с рабочего стола автоматически, чтобы не смущать устаревшей схемой.
# Связь с колёсами — только USB-UART: один модуль — один USB-кабель.
# Старые файлы прошивок схемы «мастер + слейвы» с рабочего стола убираются.
#
# Модуль датчиков — отдельная плата на своём USB (firmware/sensor_module): у неё
# своя прошивка, и без файла на рабочем столе её просто нечем прошить —
# оператор искал её в репозитории и не находил рядом с колёсами.
#
# Файл переписывается только если содержимое изменилось: актуальная копия
# не трогается (даже время изменения сохраняется). Ошибка копирования не
# критична для запуска робота — вызывающий скрипт предупреждает и идёт дальше.
set -uo pipefail
cd "$(dirname "$0")/.."
ROOT="$PWD"

# Где лежит рабочий стол. Порядок поиска:
#   1) каталог, где уже стоит ярлык «Запустить робот» (robot-control.desktop) —
#      файлы обязаны оказаться рядом с ярлыком, что бы ни думал xdg;
#   2) xdg-user-dir DESKTOP — но НЕ само $HOME: при не настроенном каталоге
#      xdg-user-dir отдаёт $HOME, и файлы «пропадали» бы в домашней папке;
#   3) известные имена каталога в разных локалях (Desktop, «Рабочий стол»,
#      Skrivebord, …) — какой существует;
#   4) иначе создаём ~/Desktop.
find_desktop() {
  local candidate
  for candidate in "$HOME"/*/; do
    candidate="${candidate%/}"
    if [[ -f "$candidate/robot-control.desktop" ]]; then
      printf '%s' "$candidate"
      return
    fi
  done
  if command -v xdg-user-dir >/dev/null 2>&1; then
    candidate="$(xdg-user-dir DESKTOP 2>/dev/null || true)"
    if [[ -n "$candidate" && "$candidate" != "$HOME" && -d "$candidate" ]]; then
      printf '%s' "$candidate"
      return
    fi
  fi
  for candidate in "$HOME/Desktop" "$HOME/Рабочий стол" "$HOME/Рабочая область" \
                   "$HOME/Робочий стіл" "$HOME/Skrivebord" "$HOME/Skrivbord" \
                   "$HOME/Schreibtisch" "$HOME/Escritorio" "$HOME/Bureau" \
                   "$HOME/Pulpit" "$HOME/Scrivania" "$HOME/Área de trabalho"; do
    if [[ -d "$candidate" ]]; then
      printf '%s' "$candidate"
      return
    fi
  done
  printf '%s' "$HOME/Desktop"
}

DESK="$(find_desktop)"
mkdir -p "$DESK" || { echo "[firmware] не удалось создать папку рабочего стола: $DESK" >&2; exit 1; }

# Старые файлы прошивок, которые больше не используются — убираем с рабочего стола,
# чтобы не было соблазна прошить устаревшую версию:
#   * motor_master/motor_node: схема «мастер + слейвы по I²C», давно удалена из репозитория
#   * motor_wheel_FL/FR/RL/RR: схема 4 платы по одному колесу, заменена на 2 двухканальных модуля
for stale in "$DESK"/motor_master*.ino "$DESK"/motor_node*.ino \
             "$DESK"/motor_wheel_FL.ino "$DESK"/motor_wheel_FR.ino \
             "$DESK"/motor_wheel_RL.ino "$DESK"/motor_wheel_RR.ino \
             "$DESK"/motor_wheel.ino; do
  [[ -f "$stale" ]] || continue
  rm -f -- "$stale" && echo "[firmware] убрана устаревшая прошивка: $(basename "$stale")"
done

FAILED=0
sync_one() {
  local src="$1" title="$2" dst tmp
  dst="$DESK/$(basename "$src")"
  if [[ ! -f "$src" ]]; then
    echo "[firmware] нет исходника прошивки $title: $src" >&2
    FAILED=1
    return
  fi
  if [[ -f "$dst" ]] && cmp -s "$src" "$dst"; then
    echo "[firmware] $title: на рабочем столе уже актуальная версия ($(basename "$src"))"
    return
  fi
  # Через временный файл + mv: прерванное копирование не оставит на рабочем
  # столе половину прошивки, которую Arduino IDE потом не соберёт.
  tmp="$dst.tmp.$$"
  if cp -- "$src" "$tmp" && mv -f -- "$tmp" "$dst"; then
    echo "[firmware] $title: прошивка обновлена на рабочем столе: $dst"
  else
    rm -f "$tmp"
    echo "[firmware] не удалось скопировать прошивку $title в $dst" >&2
    FAILED=1
  fi
}

# Прошивка двухканального модуля: тип (передний/задний) уже вписан в MODULE_TYPE,
# править файл не нужно. Два файла вместо четырёх; не перепутать FRONT и REAR.
make_module() {
  local mtype="$1" src dst tmp
  src="$ROOT/firmware/motor_dual_module/motor_dual_module.ino"
  dst="$DESK/motor_dual_${mtype}.ino"
  if [[ ! -f "$src" ]]; then
    echo "[firmware] нет исходника прошивки модуля: $src" >&2
    FAILED=1
    return
  fi
  tmp="$dst.tmp.$$"
  if ! sed -e "s/^#define MODULE_TYPE .*/#define MODULE_TYPE ${mtype}/" \
           -- "$src" >"$tmp"; then
    rm -f "$tmp"
    echo "[firmware] не удалось собрать motor_dual_${mtype}.ino" >&2
    FAILED=1
    return
  fi
  if [[ -f "$dst" ]] && cmp -s "$tmp" "$dst"; then
    rm -f "$tmp"
    if [[ "$mtype" == "FRONT" ]]; then
      echo "[firmware] Передний модуль (FL+FR): на рабочем столе уже актуальная версия"
    else
      echo "[firmware] Задний модуль (RL+RR): на рабочем столе уже актуальная версия"
    fi
    return
  fi
  if mv -f -- "$tmp" "$dst"; then
    if [[ "$mtype" == "FRONT" ]]; then
      echo "[firmware] Передний модуль (FL+FR): прошивка на рабочем столе: $dst"
    else
      echo "[firmware] Задний модуль (RL+RR): прошивка на рабочем столе: $dst"
    fi
  else
    rm -f "$tmp"
    echo "[firmware] не удалось скопировать прошивку модуля ${mtype} в $dst" >&2
    FAILED=1
  fi
}

sync_one "$ROOT/firmware/motor_dual_module/motor_dual_module.ino" "двухканальный модуль (шаблон: MODULE_TYPE в начале файла)"
make_module FRONT
make_module REAR
# Модуль датчиков: одна плата, своя прошивка — рядом с колёсами, чтобы всё
# железо робота прошивалось с рабочего стола, а не из репозитория.
sync_one "$ROOT/firmware/sensor_module/sensor_module.ino" \
         "модуль датчиков (свет, замок, карты, компас)"

exit "$FAILED"
