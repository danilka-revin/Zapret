#!/usr/bin/env bash
#
# Публикатор глубины Kinect 360 (POST /api/kinect/depth на бортовой 8090).
#
#   ./scripts/kinect_depth.sh                # в фоне, pid в var/kinect-depth.pid
#   ./scripts/kinect_depth.sh --foreground  # для systemd (процесс не фонится)
#   ./scripts/kinect_depth.sh --list-backends # диагностика: что установлено/нет
#
# Требует выбранный RC_KINECT_PORT, libfreenect и PyUSB/libusb; иначе
# завершится без потока; supervisor/systemd повторит попытку позднее.
# Список доступных драйверов: ./scripts/kinect_depth_publisher.py --list-backends
#
# Остановка: ./scripts/stop.sh (или systemctl stop robot-kinect-depth).
#
set -euo pipefail
cd "$(dirname "$0")/.."

VAR_DIR="${RC_VAR_DIR:-var}"
PIDFILE="$VAR_DIR/kinect-depth.pid"
LOGFILE="$VAR_DIR/kinect-depth.log"
PY=".venv/bin/python"
[[ -x "$PY" ]] || PY="python3"
read_env() {
  local key="$1" value
  value="$(printenv "$key" 2>/dev/null || true)"
  if [[ -z "$value" ]]; then
    value="$(grep -E "^${key}=" .env 2>/dev/null | tail -n 1 | cut -d= -f2- || true)"
  fi
  value="${value%\"}"; value="${value#\"}"
  printf '%s' "$value"
}
# The UI persists its selection in this file, possibly after the kiosk's
# environment was loaded. A saved value (including an empty one) wins over
# that stale inherited environment on every publisher restart.
PORTS_FILE="${RC_DEVICE_PORTS_FILE:-.env}"
if [[ -f "$PORTS_FILE" ]] && grep -q '^RC_KINECT_PORT=' "$PORTS_FILE"; then
  RC_KINECT_PORT="$(grep '^RC_KINECT_PORT=' "$PORTS_FILE" | tail -n 1 | cut -d= -f2-)"
  RC_KINECT_PORT="${RC_KINECT_PORT%\"}"; RC_KINECT_PORT="${RC_KINECT_PORT#\"}"
  RC_KINECT_PORT="${RC_KINECT_PORT%\'}"; RC_KINECT_PORT="${RC_KINECT_PORT#\'}"
  export RC_KINECT_PORT
elif [[ -z "${RC_KINECT_PORT:-}" ]]; then
  RC_KINECT_PORT="$(read_env RC_KINECT_PORT)"
  export RC_KINECT_PORT
fi
if [[ -z "${RC_ROS_PREFIX:-}" ]]; then
  RC_ROS_PREFIX="$(read_env RC_ROS_PREFIX)"
  export RC_ROS_PREFIX
fi
FOREGROUND=0
REPLACE_LEGACY=0
for arg in "$@"; do
  [[ "$arg" == "--foreground" ]] && FOREGROUND=1
  [[ "$arg" == "--replace-legacy" ]] && REPLACE_LEGACY=1
done

log() { printf '\033[1;32m[kinect]\033[0m %s\n' "$*"; }
mkdir -p "$VAR_DIR"

# rclpy виден только внутри окружения ROS 2. Подключаем его ДО проверки
# драйверов, включая --list-backends, иначе ROS-бэкенд всегда выглядел бы отсутствующим.
if [[ -z "${RC_ROS_PREFIX:-}" ]]; then
  for setup in /opt/ros/*/setup.bash; do
    [[ -f "$setup" ]] || continue
    RC_ROS_PREFIX="$(dirname "$setup")"
    export RC_ROS_PREFIX
    break
  done
fi
if [[ -n "${RC_ROS_PREFIX:-}" && -f "$RC_ROS_PREFIX/setup.bash" ]]; then
  # ROS Rolling setup can read unset variables; source it outside nounset mode.
  # shellcheck disable=SC1091
  set +u
  source "$RC_ROS_PREFIX/setup.bash" || log "ROS environment could not be sourced; continuing without it."
  set -u
fi

# Явная диагностика работает даже когда публикатор уже запущен: показываем
# все три бэкенда, а не только «ничего не найдено».
if [[ "${1:-}" == "--list-backends" ]]; then
  exec "$PY" scripts/kinect_depth_publisher.py --list-backends
fi

if [[ "$(read_env RC_KINECT_PUBLISHER_AUTOSTART)" == "0" ]]; then
  log "автозапуск отключён через RC_KINECT_PUBLISHER_AUTOSTART=0."
  exit 3
fi

if [[ ( "$FOREGROUND" -eq 0 || "$REPLACE_LEGACY" -eq 1 ) && -f "$PIDFILE" ]]; then
  pid="$(cat "$PIDFILE" 2>/dev/null || true)"
  running_port="$(cat "$PIDFILE.port" 2>/dev/null || true)"
  if [[ "$pid" =~ ^[0-9]+$ ]] && kill -0 "$pid" 2>/dev/null; then
    command="$(ps -p "$pid" -o args= 2>/dev/null || true)"
    if [[ "$command" == *scripts/kinect_depth_publisher.py* ]]; then
      if [[ "$REPLACE_LEGACY" -eq 0 && -n "${RC_KINECT_PORT:-}" && "$running_port" == "$RC_KINECT_PORT" ]]; then
        log "публикатор уже работает (pid $pid, $running_port)."
        exit 0
      fi
      log "порт Kinect изменился или сброшен; останавливаю старый publisher (pid $pid)."
      kill "$pid" 2>/dev/null || true
      for _ in {1..20}; do
        kill -0 "$pid" 2>/dev/null || break
        sleep 0.1
      done
      kill -0 "$pid" 2>/dev/null && kill -KILL "$pid" 2>/dev/null || true
    else
      log "устаревший PID-файл Kinect; процесс $pid не затрагиваю."
    fi
  fi
  rm -f "$PIDFILE" "$PIDFILE.port"
fi

# Foreground (systemd/kiosk supervisor) and legacy background launchers must
# never open the same libfreenect device concurrently. FD 8 survives exec.
if ! command -v flock >/dev/null 2>&1; then
  log "нет flock: не могу безопасно защитить Kinect от двойного запуска."
  exit 1
fi
exec 8>"$VAR_DIR/kinect-depth.lock"
if ! flock -n 8; then
  log "Kinect уже занят другим публикатором."
  exit 0
fi

if [[ -z "${RC_KINECT_PORT:-}" ]]; then
  log "NUI Camera не выбран во вкладке «Устройства» (RC_KINECT_PORT); глубину не запускаю."
  exit 0
fi

# Проверяем драйверы ДО запуска: --source auto сам честно упадёт без них,
# но тогда systemd будет бесконечно перезапускать заведомо мёртвый процесс.
INSTALLED="$($PY scripts/kinect_depth_publisher.py --list-backends \
  | $PY -c 'import json,sys; print(",".join(json.load(sys.stdin).get("installed", [])))')"
if [[ ",${INSTALLED}," != *,freenect,* ]]; then
  log "для привязки RC_KINECT_PORT нужен backend freenect (найдены: ${INSTALLED:-нет}). См. requirements-kinect.txt."
  exit 0
fi
if ! "$PY" -c 'import usb.core, usb.backend.libusb1; assert usb.backend.libusb1.get_backend() is not None' >/dev/null 2>&1; then
  log "не найден PyUSB/libusb-1.0 backend: установите pyusb и libusb-1.0, иначе порт нельзя сопоставить с индексом libfreenect."
  exit 0
fi

TARGET_PORT="${RC_KINECT_TARGET_PORT:-$(read_env RC_KIOSK_PORT)}"
TARGET_PORT="${TARGET_PORT:-8090}"
if [[ ! "$TARGET_PORT" =~ ^[0-9]{1,5}$ ]] || (( 10#$TARGET_PORT < 1 || 10#$TARGET_PORT > 65535 )); then
  log "неверный порт киоска для Kinect."
  exit 1
fi
TARGET_PORT=$((10#$TARGET_PORT))
TARGET_URL="http://127.0.0.1:${TARGET_PORT}/api/kinect/depth"
if [[ "$FOREGROUND" -eq 1 ]]; then
  log "публикатор глубины: $INSTALLED (foreground)."
  exec "$PY" scripts/kinect_depth_publisher.py --source auto --url "$TARGET_URL"
fi

"$PY" scripts/kinect_depth_publisher.py --source auto --url "$TARGET_URL" >> "$LOGFILE" 2>&1 &
pid=$!
echo "$pid" > "$PIDFILE"
printf '%s\n' "$RC_KINECT_PORT" > "$PIDFILE.port"
log "публикатор глубины запущен: драйверы $INSTALLED, pid $pid, порт $RC_KINECT_PORT, лог $LOGFILE."
