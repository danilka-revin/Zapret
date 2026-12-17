/*
 * ============================================================================
 * Двухканальный моторный модуль Zapret fw35
 * ============================================================================
 * Одна Arduino Mega 2560 управляет двумя колесными каналами (руль + тяга).
 * FRONT CH1=FL, CH2=FR; REAR CH1=RL, CH2=RR.
 * Правые колёса FR/RR имеют зеркальное направление DIR тяги.
 *
 * Распиновка каналов одинакова (см. docs/motor_modules_datasheet.md):
 *   ┌─────────────────────────┬─────────────────────────┐
 *   │ КАНАЛ 1                 │ КАНАЛ 2                 │
 *   ├─────────────────────────┼─────────────────────────┤
 *   │ D6  TB6600 PUL          │ D9  TB6600 PUL          │
 *   │ D7  TB6600 DIR          │ D10 TB6600 DIR          │
 *   │ D8  TB6600 ENA          │ D11 TB6600 ENA          │
 *   │ D3  BLDC PWM  (Servo)   │ D12 BLDC PWM  (Servo)   │
 *   │ D4  BLDC DIR            │ D23 BLDC DIR            │
 *   │ D5  BLDC BRAKE          │ D24 BLDC BRAKE          │
 *   │ D19 BLDC SC  (тахометр) │ D21 BLDC SC  (тахометр) │
 *   │ D18 Оптодатчик нуля     │ D25 Оптодатчик нуля     │
 *   │ D2  Энкодер KY-040 CLK  │ D20 Энкодер KY-040 CLK  │
 *   │ D22 Энкодер KY-040 DT   │ D26 Энкодер KY-040 DT   │
 *   └─────────────────────────┴─────────────────────────┘
 *   Пин STOP у ОБОИХ ZS-Z11H НИКУДА НЕ ПОДКЛЮЧАЕТСЯ (изолировать).
 *
 * fw34: @C CH1|CH2|BOARD CRC16, '-' означает пустое поле.
 *   * Сервер помещает «w FL 12.5», «t FR -8» и т.д. в свой канал;
 *     имена каналов и CRC проверяются до выполнения всего пакета.
 *     Старые незащищённые команды не выполняются, кроме аварийных b и s q.
 *   * Телеметрия выдаёт ДВА кадра @TLM в цикле (один на каждое колесо)
 *     с CRC16/Modbus и правильным mod=FL/FR/RL/RR.
 *   * Добавлена команда «u <COL> 0|1» для разблокировки/блокировки руля
 *     (ENA=LOW/HIGH на TB6600, чтобы можно было повернуть колесо рукой).
 *   * Потенциометра нет; поля pot/pm/ph передаются как 0/0/0.
 *   * Энкодеры KY-040: включаются командой «e1» с борта (по умолч. выключены).
 * ============================================================================
 */

#include <Servo.h>

// ======================== КОНФИГУРАЦИЯ СБОРКИ =============================
// Выберите тип модуля перед прошивкой.
//
// Токены FRONT/REAR обязаны быть числами: необъявленный идентификатор в
// препроцессоре превращается в 0, поэтому «#if MODULE_TYPE == FRONT» давал
// бы «0 == 0» и у ЗАДНЕГО модуля остались бы имена FL/FR (обе платы
// заявляли бы FL — сервер ловил бы «Два порта сообщают FL»). А в C++
// выражение «MODULE_TYPE==FRONT» вообще не компилируется: 'FRONT' was not
// declared in this scope. Числа снимают обе проблемы; строку ниже меняет
// scripts/sync_firmware_desktop.sh (sed по «^#define MODULE_TYPE»).
#ifndef FRONT
#define FRONT 1
#endif
#ifndef REAR
#define REAR 2
#endif
#ifndef MODULE_TYPE
#define MODULE_TYPE FRONT
//#define MODULE_TYPE REAR
#endif

// Скорость порта и прочие константы
#define SERIAL_BAUD               115200
#define FIRMWARE_PROTOCOL         35     // fw35: checked packets and corrected direct drive
#define SERIAL_LINE_CAPACITY      192
#define FAST_TELEMETRY_PERIOD_MS  30     // @F каждые 30 мс
#define FULL_TELEMETRY_PERIOD_MS  200    // @TLM каждые 200 мс
#define SERIAL_LINE_TIMEOUT_MS    1000

// Пределы руля и шаговика
#define STEER_LIMIT_DEG           100.0f
#define STEPS_PER_DEGREE          133.3333f
#define STEP_PULSE_PERIOD_US      100    // 10 кГц → ~75°/с
#define CALIB_STEP_PERIOD_US      2000   // 500 Гц при поиске нуля
#define TICK_US                   50     // 20 кГц таймер (тик 50 мкс)
#define STEP_DIR_PLUS_LEVEL       HIGH
#define STEP_DIR_MINUS_LEVEL      LOW
#define STEP_ENABLE_LEVEL         HIGH   // ENA = HIGH — руль включён
#define HALF_PULSE_TICKS          ((STEP_PULSE_PERIOD_US + TICK_US/2) / TICK_US)
#define CALIB_HALF_PULSE_TICKS    ((CALIB_STEP_PERIOD_US + TICK_US/2) / TICK_US)
#define CALIB_HALF_RANGE          125.0f
#define CALIB_MAX_FLAG_DEGREES    30.0f
#define CALIB_CLEARANCE_DEGREES   5.0f
#define OPTO_DEBOUNCE_TICKS       4      // 4 * 50 мкс = 200 мкс

// BLDC
#define BLDC_NEUTRAL_US           1500
#define BLDC_DIR_FORWARD          HIGH
#define BLDC_BRAKE_ACTIVE         HIGH
#define DRIVE_MAX_PERCENT         100
#define DRIVE_HEARTBEAT_MS        650    // watchdog тяги
#define TACH_MIN_EDGE_US          200    // отсечка дребезга SC
#define TACH_MAX_SILENCE_US       1500000
#define TACH_EDGES_PER_REV        90
#define TACH_SAMPLE_PERIOD_MS     500

// Энкодер KY-040
#define ENCODER_DEBOUNCE_TICKS    3      // антидребезг в тиках таймера
#define ENCODER_CPR               20     // импульсов/оборот (прямой вал)
#define ENCODER_GEAR              1.0f   // передаточное число (если редуктор)
#define ENCODER_TICKS_PER_DEG     ((ENCODER_CPR * 4 * ENCODER_GEAR) / 360.0f)

// Роли каналов по проверенному физическому расположению колёс.
// Направление тяги зеркалим по физической стороне, а не просто роли канала 2.
#if MODULE_TYPE == FRONT
  #define WHEEL1_NAME  "FL"   // FRONT CH1 — переднее левое
  #define WHEEL2_NAME  "FR"   // FRONT CH2 — переднее правое
  #define WHEEL1_INVERT_DIR 0
  #define WHEEL2_INVERT_DIR 1
#else
  #define WHEEL1_NAME  "RL"   // REAR CH1 — заднее левое
  #define WHEEL2_NAME  "RR"   // REAR CH2 — заднее правое
  #define WHEEL1_INVERT_DIR 0
  #define WHEEL2_INVERT_DIR 1
#endif

// Пины — канал 1
#define W1_STEP_PUL    6
#define W1_STEP_DIR    7
#define W1_STEP_ENA    8
#define W1_BLDC_PWM    3
#define W1_BLDC_DIR    4
#define W1_BLDC_BRAKE  5
#define W1_BLDC_SC     19
#define W1_OPTO        18
#define W1_ENC_CLK     2
#define W1_ENC_DT      22

// Пины — канал 2
#define W2_STEP_PUL    9
#define W2_STEP_DIR    10
#define W2_STEP_ENA    11
#define W2_BLDC_PWM    12
#define W2_BLDC_DIR    23
#define W2_BLDC_BRAKE  24
#define W2_BLDC_SC     21
#define W2_OPTO        25
#define W2_ENC_CLK     20
#define W2_ENC_DT      26

// ======================== СТРУКТУРА СОСТОЯНИЯ КОЛЕСА ======================
#define OPTO_WATCH_NONE   0
#define OPTO_WATCH_ACTIVE 1   // ждём срабатывания (LOW)
#define OPTO_WATCH_CLEAR  2   // ждём схода с флажка (HIGH)
#define TLM_LINE_CAPACITY 320
#define QUEUE_CAPACITY    8

typedef enum { CAL_IDLE, CAL_EXIT_PLUS, CAL_FAST_PLUS, CAL_CLEAR_PLUS,
               CAL_SLOW_MINUS, CAL_EXIT_MINUS, CAL_CLEAR_MINUS, CAL_SLOW_PLUS,
               CAL_GO_ZERO } cal_state_t;

struct Wheel {
  // ---- шаговик ----
  volatile int32_t  step;
  volatile int32_t  target_step;
  volatile bool     is_moving;
  volatile bool     pulse_high;
  volatile uint8_t  half_period_ticks;
  volatile uint8_t  tick_count;
  int8_t            step_dir;
  int               pul_pin, dir_pin, ena_pin;
  // ---- оптодатчик ----
  volatile uint8_t  opto_watch;
  volatile uint8_t  opto_match;
  volatile bool     opto_event;
  volatile int32_t  opto_event_step;
  int32_t           zero_step;
  bool              calibrated;
  bool              homed_opto;
  int               opto_pin;
  // ---- калибровка ----
  cal_state_t       cal_state;
  int32_t           cal_target;
  bool              calib_running;
  uint8_t           calib_error;
  // ---- BLDC ----
  Servo             servo;
  int               pwm_pin, bldc_dir_pin, brk_pin, sc_pin;
  bool              dir_invert;
  int               drive_percent;
  int               servo_us;
  uint8_t           servo_value; // actual v value, or equivalent t scale
  bool              brake_active;
  uint32_t          last_drive_ms;
  // ---- тахометр ----
  volatile uint32_t tach_edges;
  volatile uint32_t tach_sum_us;
  volatile uint16_t tach_count;
  volatile uint32_t tach_last_period_us;
  volatile bool     tach_has_edge;
  volatile uint32_t tach_last_edge_us;
  uint16_t          rpm_x10;
  uint16_t          tach_hz;
  // ---- энкодер KY-040 (замена потенциометра) ----
  int               enc_clk_pin, enc_dt_pin;
  volatile int32_t  enc_ticks;
  volatile uint8_t  enc_last_clk;
  volatile uint8_t  enc_last_dt;
  volatile uint8_t  enc_debounce;
  int32_t           enc_zero_ticks;       // тики энкодера в положении 0°
  bool              enc_calibrated;       // ноль энкодера задан (q)
  bool              enc_mode;             // em=1: доводка угла по энкодеру
  bool              enc_hold;             // eh=1: активное непрерывное удержание
  bool              enc_feedback_pending; // ждать доводки после команды поворота
  int32_t           enc_hold_target_step; // целевые шаги, к которым тянем
  uint32_t          enc_hold_check_ms;    // следующая проверка дрейфа
  // ---- монитор ----
  const char        *name;
  uint32_t          brake_id;
  uint32_t          brake_id_ms;
  uint32_t          live_id;
  uint32_t          live_seq;
  bool              moving_confirm;
};

// ВАЖНО: старый avr-gcc 5.4 в комплекте Arduino 1.8.19 не поддерживает designated
// initializers для структур с нетривиальными типами (Servo имеет конструктор):
//   "sorry, unimplemented: non-trivial designated initializers not supported"
// Поэтому объявляем w[2] как zero-init глобал (все поля = 0, Servo сконструируется
// нулевым конструктором), а пины/имена/состояния проставляем в init_wheels(),
// вызываемой первой строкой setup().
Wheel w[2];

static void init_wheel(Wheel &wh, int pul, int dir, int ena, int opto,
                       int pwm, int bldc_dir, int brk, int sc,
                       int enc_clk, int enc_dt, bool inv, const char *nm) {
  noInterrupts();
  wh.step = 0; wh.target_step = 0; wh.is_moving = false; wh.pulse_high = false;
  wh.half_period_ticks = 0; wh.tick_count = 0;
  wh.step_dir = 0;
  wh.opto_watch = 0; wh.opto_match = 0; wh.opto_event = false; wh.opto_event_step = 0;
  wh.tach_edges = 0; wh.tach_sum_us = 0; wh.tach_count = 0;
  wh.tach_last_period_us = 0; wh.tach_has_edge = false; wh.tach_last_edge_us = 0;
  wh.enc_ticks = 0; wh.enc_last_clk = 0; wh.enc_last_dt = 0; wh.enc_debounce = 0;
  interrupts();

  wh.pul_pin = pul; wh.dir_pin = dir; wh.ena_pin = ena;
  wh.opto_pin = opto;
  wh.pwm_pin = pwm; wh.bldc_dir_pin = bldc_dir; wh.brk_pin = brk; wh.sc_pin = sc;
  wh.dir_invert = inv;
  wh.enc_clk_pin = enc_clk; wh.enc_dt_pin = enc_dt;

  wh.zero_step = 0; wh.calibrated = false; wh.homed_opto = false;
  wh.cal_state = CAL_IDLE; wh.cal_target = 0;
  wh.calib_running = false; wh.calib_error = false;
  wh.drive_percent = 0; wh.servo_us = BLDC_NEUTRAL_US; wh.servo_value = 0; wh.brake_active = false;
  wh.last_drive_ms = 0;
  wh.rpm_x10 = 0; wh.tach_hz = 0;
  wh.enc_zero_ticks = 0; wh.enc_calibrated = false;
  wh.enc_mode = false; wh.enc_hold = false;
  wh.enc_feedback_pending = false; wh.enc_hold_target_step = 0;
  wh.enc_hold_check_ms = 0;
  wh.name = nm;
  wh.brake_id = 0; wh.brake_id_ms = 0; wh.live_id = 0; wh.live_seq = 0; wh.moving_confirm = false;
}

static void init_wheels() {
  init_wheel(w[0],
    W1_STEP_PUL, W1_STEP_DIR, W1_STEP_ENA, W1_OPTO,
    W1_BLDC_PWM, W1_BLDC_DIR, W1_BLDC_BRAKE, W1_BLDC_SC,
    W1_ENC_CLK, W1_ENC_DT, (WHEEL1_INVERT_DIR != 0), WHEEL1_NAME);
  init_wheel(w[1],
    W2_STEP_PUL, W2_STEP_DIR, W2_STEP_ENA, W2_OPTO,
    W2_BLDC_PWM, W2_BLDC_DIR, W2_BLDC_BRAKE, W2_BLDC_SC,
    W2_ENC_CLK, W2_ENC_DT, (WHEEL2_INVERT_DIR != 0), WHEEL2_NAME);
}

bool encoders_enabled_global = false;
uint8_t  serial_buf[SERIAL_LINE_CAPACITY];
uint8_t  serial_len = 0;
bool serial_discard = false;
uint32_t serial_last_ms = 0;
uint32_t last_fast_tlm_ms = 0;
uint32_t last_full_tlm_ms = 0;
uint32_t last_tach_sample_ms = 0;
uint32_t brake_seq = 0;
uint32_t neutral_id = 0;
bool     neutral_locked = false;

// ======================== УТИЛИТЫ =========================================
uint16_t crc16(const char* data, uint16_t len) {
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < len; ++i) {
    crc ^= (uint8_t)data[i];
    for (uint8_t b = 0; b < 8; ++b)
      crc = (crc & 1) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
  }
  return crc;
}

int32_t deg_to_steps(float deg) { return (int32_t)(deg * STEPS_PER_DEGREE); }
float steps_to_deg(int32_t steps) { return steps / STEPS_PER_DEGREE; }

bool opto_active(Wheel& wh) { return digitalRead(wh.opto_pin) == LOW; }

void set_brake(Wheel& wh, bool on) {
  wh.brake_active = on;
  digitalWrite(wh.brk_pin, on ? BLDC_BRAKE_ACTIVE : !BLDC_BRAKE_ACTIVE);
  if (on) {
    wh.servo.writeMicroseconds(BLDC_NEUTRAL_US);
    wh.servo_us = BLDC_NEUTRAL_US;
    wh.servo_value = 0;
  }
}

void set_drive(Wheel& wh, int percent) {
  percent = constrain(percent, -(int)DRIVE_MAX_PERCENT, (int)DRIVE_MAX_PERCENT);
  int previous = wh.drive_percent;
  wh.drive_percent = percent;
  wh.last_drive_ms = millis();
  if (percent == 0) {
    wh.brake_id = 0; wh.brake_id_ms = 0;
    wh.live_id = 0; wh.live_seq = 0;
    set_brake(wh, true);
    return;
  }
  wh.brake_id = 0;
  bool fwd = percent > 0;
  if (wh.dir_invert) fwd = !fwd;
  if (previous && ((previous > 0) != (percent > 0))) {
    set_brake(wh, true);
    delayMicroseconds(100);
  }
  digitalWrite(wh.bldc_dir_pin, fwd ? BLDC_DIR_FORWARD : !BLDC_DIR_FORWARD);
  set_brake(wh, false);
  int us = BLDC_NEUTRAL_US + map(abs(percent), 0, 100, 0, 500);
  us = constrain(us, 1000, 2000);
  wh.servo.writeMicroseconds(us);
  wh.servo_us = us;
  wh.servo_value = (uint8_t)map(us, 1500, 2000, 0, 180);
}

// v uses the same 0..150 Servo.write scale as the computer and fw26.
// DIR is separate; a change of direction first applies the brake.
void set_direct_drive(Wheel& wh, uint8_t value, bool forward) {
  wh.live_id = 0; wh.live_seq = 0;
  if (!value) { set_drive(wh, 0); return; }
  int percent = ((int)value * 100 + 90) / 180;
  if (!forward) percent = -percent;
  if (wh.drive_percent && ((wh.drive_percent > 0) != (percent > 0))) {
    set_brake(wh, true);
    delayMicroseconds(100);
  }
  bool fwd = forward != wh.dir_invert;
  digitalWrite(wh.bldc_dir_pin, fwd ? BLDC_DIR_FORWARD : !BLDC_DIR_FORWARD);
  set_brake(wh, false);
  wh.servo.write(value);
  wh.servo_value = value;
  wh.drive_percent = percent;
  wh.last_drive_ms = millis();
  wh.brake_id = 0;
}

// ======================== ОБРАБОТЧИКИ ПРЕРЫВАНИЙ ==========================
// ------- Таймер 2: генерация шагов обоих рулей 20 кГц -------
ISR(TIMER2_COMPA_vect) {
  for (uint8_t i = 0; i < 2; ++i) {
    Wheel& wh = w[i];
    // Encoder debounce MUST tick every ISR tick (even when stopped), otherwise
    // debounce counter stays >0 forever and further encoder edges are ignored.
    if (wh.enc_debounce) wh.enc_debounce--;
    // оптодатчик
    if (wh.opto_watch != OPTO_WATCH_NONE) {
      bool active = (digitalRead(wh.opto_pin) == LOW);
      bool want = (wh.opto_watch == OPTO_WATCH_ACTIVE);
      if (active == want) {
        if (++wh.opto_match >= OPTO_DEBOUNCE_TICKS) {
          wh.opto_watch = OPTO_WATCH_NONE;
          wh.opto_event = true;
          wh.opto_event_step = wh.step + (wh.pulse_high ? wh.step_dir : 0);
          wh.is_moving = false;
        }
      } else wh.opto_match = 0;
    }
    if (!wh.is_moving) {
      wh.tick_count = 0;
      if (wh.pulse_high) {
        digitalWrite(wh.pul_pin, LOW);
        wh.pulse_high = false;
        wh.step += wh.step_dir;
      }
      continue;
    }
    if (wh.step == wh.target_step) { wh.is_moving = false; wh.tick_count = 0; continue; }
    if (++wh.tick_count < wh.half_period_ticks) continue;
    wh.tick_count = 0;
    if (!wh.pulse_high) { digitalWrite(wh.pul_pin, HIGH); wh.pulse_high = true; }
    else {
      digitalWrite(wh.pul_pin, LOW); wh.pulse_high = false;
      wh.step += wh.step_dir;
      if (wh.step == wh.target_step) wh.is_moving = false;
    }
  }
}

// ------- Тахометры (два пина) -------
void tach_isr(Wheel* wh) {
  uint32_t now = micros();
  if (!wh->tach_has_edge) { wh->tach_has_edge = true; wh->tach_last_edge_us = now; wh->tach_edges++; return; }
  uint32_t interval = now - wh->tach_last_edge_us;
  if (interval < TACH_MIN_EDGE_US) return;
  wh->tach_last_edge_us = now;
  wh->tach_edges++;
  if (interval > TACH_MAX_SILENCE_US) {
    wh->tach_last_period_us = 0; wh->tach_sum_us = 0; wh->tach_count = 0; return;
  }
  wh->tach_last_period_us = interval;
  if (wh->tach_count < 0xFFFF) { wh->tach_sum_us += interval; wh->tach_count++; }
}
void tach0ISR() { tach_isr(&w[0]); }
void tach1ISR() { tach_isr(&w[1]); }

// ------- Энкодеры -------
void enc_isr(Wheel* wh) {
  uint8_t clk = digitalRead(wh->enc_clk_pin);
  uint8_t dt  = digitalRead(wh->enc_dt_pin);
  if (clk == wh->enc_last_clk && dt == wh->enc_last_dt) return;
  wh->enc_last_clk = clk; wh->enc_last_dt = dt;
  if (wh->enc_debounce) return;
  wh->enc_debounce = ENCODER_DEBOUNCE_TICKS;
  wh->enc_ticks += (dt != clk) ? 1 : -1;
}
void enc0ISR() { enc_isr(&w[0]); }
void enc1ISR() { enc_isr(&w[1]); }

// Подключить/отключить прерывания энкодера (по e0/e1)
void encoders_attach(bool on) {
  if (on) {
    attachInterrupt(digitalPinToInterrupt(W1_ENC_CLK), enc0ISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(W2_ENC_CLK), enc1ISR, CHANGE);
    noInterrupts();
    w[0].enc_ticks = 0; w[0].enc_last_clk = digitalRead(W1_ENC_CLK);
    w[0].enc_last_dt = digitalRead(W1_ENC_DT);
    w[1].enc_ticks = 0; w[1].enc_last_clk = digitalRead(W2_ENC_CLK);
    w[1].enc_last_dt = digitalRead(W2_ENC_DT);
    interrupts();
  } else {
    detachInterrupt(digitalPinToInterrupt(W1_ENC_CLK));
    detachInterrupt(digitalPinToInterrupt(W2_ENC_CLK));
  }
}

// ======================== УПРАВЛЕНИЕ РУЛЁМ ================================
void halt_steer(Wheel& wh) {
  noInterrupts();
  wh.is_moving = false;
  wh.opto_watch = OPTO_WATCH_NONE;
  interrupts();
  for (uint8_t i = 0; i < 30 && digitalRead(wh.pul_pin); ++i) delayMicroseconds(10);
}

void cancel_steering(Wheel& wh) {
  halt_steer(wh);
  if (wh.calib_running) wh.calib_error = 4;
  wh.calib_running = false;
  wh.cal_state = CAL_IDLE;
  wh.enc_feedback_pending = false;
  wh.enc_hold = false;
}

void start_steer(Wheel& wh, int32_t target, uint16_t period_us, uint8_t watch) {
  halt_steer(wh);
  int8_t dir = (target >= wh.step) ? 1 : -1;
  digitalWrite(wh.ena_pin, STEP_ENABLE_LEVEL);
  digitalWrite(wh.dir_pin, dir > 0 ? STEP_DIR_PLUS_LEVEL : STEP_DIR_MINUS_LEVEL);
  delayMicroseconds(10);
  uint16_t ticks = (period_us + TICK_US/2) / TICK_US;
  if (ticks < 1) ticks = 1;
  if (ticks > 255) ticks = 255;
  noInterrupts();
  wh.step_dir = dir;
  wh.half_period_ticks = ticks;
  wh.tick_count = 0;
  wh.target_step = target;
  wh.opto_match = 0;
  wh.opto_event = false;
  wh.opto_watch = watch;
  wh.is_moving = (target != wh.step);
  interrupts();
}

void steer_deg(Wheel& wh, float deg) {
  deg = constrain(deg, -STEER_LIMIT_DEG, STEER_LIMIT_DEG);
  wh.moving_confirm = true;
  int32_t tgt = wh.zero_step + deg_to_steps(deg);
  wh.enc_hold_target_step = tgt;
  wh.enc_feedback_pending = true;
  start_steer(wh, tgt, STEP_PULSE_PERIOD_US, OPTO_WATCH_NONE);
}

void set_zero_here(Wheel& wh) {
  noInterrupts();
  wh.zero_step = wh.step;
  interrupts();
  wh.calibrated = true;
  wh.homed_opto = false;
  wh.calib_error = 0;
}

void freewheel(Wheel& wh, bool unlock) {
  cancel_steering(wh);
  if (unlock) set_drive(wh, 0); // снимаем тягу
  digitalWrite(wh.ena_pin, unlock ? !STEP_ENABLE_LEVEL : STEP_ENABLE_LEVEL);
}

// ---- энкодер KY-040 (обратная связь по углу) ----
// Угол по энкодеру в градусах. Только при откалиброванном нуле и включённом em.
float enc_angle_deg(Wheel& wh) {
  if (!encoders_enabled_global || !wh.enc_calibrated) return 0.0f;
  int32_t ticks;
  noInterrupts(); ticks = wh.enc_ticks - wh.enc_zero_ticks; interrupts();
  return (float)ticks / (float)ENCODER_TICKS_PER_DEG;
}

// Принять текущее положение энкодера за ноль (команда q, колесо стоит в 0°).
void enc_calibrate_zero(Wheel& wh) {
  if (!encoders_enabled_global) return;
  noInterrupts(); wh.enc_zero_ticks = wh.enc_ticks; interrupts();
  wh.enc_calibrated = true;
}

// Коррекция дрейфа по энкодеру: если угол по энкодеру отличается от целевого
// больше чем на ENC_CORRECTION_THRESHOLD_DEG — подтянуть шаговик.
#define ENC_CORRECTION_THRESHOLD_DEG  0.8f
#define ENC_CORRECTION_PERIOD_MS      80
#define ENC_HOLD_SETTLE_MS            150

void enc_tick(Wheel& wh) {
  if (!encoders_enabled_global || !wh.enc_mode) return;
  if (!wh.enc_calibrated) return;
  if (wh.calib_running || wh.is_moving) {
    // Пока движется или калибруется — засечём момент старта коррекции на потом
    if (wh.is_moving) wh.enc_hold_check_ms = millis() + ENC_HOLD_SETTLE_MS;
    return;
  }
  uint32_t now = millis();
  if ((int32_t)(now - wh.enc_hold_check_ms) < 0) return;
  int32_t cur_step, tgt_step;
  noInterrupts();
  cur_step = wh.step;
  tgt_step = wh.enc_hold ? wh.enc_hold_target_step : wh.target_step;
  interrupts();
  float enc_deg = enc_angle_deg(wh);
  float tgt_deg = steps_to_deg(tgt_step - wh.zero_step);
  float err = enc_deg - tgt_deg;
  // Коррекция работает и в режиме em=1 (feedback после поворота), и при eh=1
  // (непрерывное удержание на цели). Без неё при проскальзывании шаговика
  // колесо останется не там — это и есть «автодоводка» по энкодеру.
  bool should_correct = wh.enc_hold || wh.enc_feedback_pending;
  if (should_correct && fabs(err) >= ENC_CORRECTION_THRESHOLD_DEG) {
    int32_t adj = (err > 0) ? -1 : 1;
    noInterrupts();
    wh.target_step = tgt_step;
    interrupts();
    start_steer(wh, cur_step + adj, STEP_PULSE_PERIOD_US, OPTO_WATCH_NONE);
  } else if (fabs(err) < ENC_CORRECTION_THRESHOLD_DEG / 2.0f) {
    // Доехали до цели по энкодеру — снимаем флаг ожидания feedback.
    wh.enc_feedback_pending = false;
  }
  wh.enc_hold_check_ms = now + ENC_CORRECTION_PERIOD_MS;
}

// ---- калибровка (автомат состояний) ----
void cal_step(Wheel& wh, cal_state_t next, int32_t delta, uint16_t period, uint8_t watch) {
  wh.cal_state = next;
  start_steer(wh, wh.step + delta, period, watch);
}

void calibrate_tick(Wheel& wh) {
  if (!wh.calib_running) return;
  if (wh.is_moving) return;
  if (!wh.opto_event) {
    // End of search without the expected edge: do not claim success or
    // leave the channel calibrating forever.
    wh.calib_running = false;
    wh.calib_error = 1;
    wh.calibrated = false;
    wh.cal_state = CAL_IDLE;
    return;
  }
  wh.opto_event = false;
  int32_t hit = wh.opto_event_step;
  switch (wh.cal_state) {
    case CAL_EXIT_PLUS: { // выехать из флажка в плюс
      wh.cal_state = CAL_FAST_PLUS;
      start_steer(wh, hit + deg_to_steps(CALIB_HALF_RANGE), STEP_PULSE_PERIOD_US, OPTO_WATCH_ACTIVE);
      break;
    }
    case CAL_FAST_PLUS: { // сработал опто при движении в +
      cal_step(wh, CAL_CLEAR_PLUS, deg_to_steps(-CALIB_CLEARANCE_DEGREES), STEP_PULSE_PERIOD_US, OPTO_WATCH_CLEAR);
      break;
    }
    case CAL_CLEAR_PLUS: { // прошли флажок назад
      cal_step(wh, CAL_SLOW_MINUS, deg_to_steps(-(CALIB_MAX_FLAG_DEGREES + CALIB_CLEARANCE_DEGREES)*2),
               CALIB_STEP_PERIOD_US, OPTO_WATCH_ACTIVE);
      break;
    }
    case CAL_SLOW_MINUS: { // медленное срабатывание — ноль
      noInterrupts(); wh.zero_step = hit; interrupts();
      wh.calibrated = true;
      wh.homed_opto = true;
      wh.calib_running = false;
      wh.calib_error = false;
      start_steer(wh, wh.zero_step, CALIB_STEP_PERIOD_US, OPTO_WATCH_NONE);
      break;
    }
    default: wh.calib_running = false; break;
  }
}

void start_calibration(Wheel& wh) {
  wh.calib_running = true;
  wh.calib_error = false;
  wh.moving_confirm = false;
  // Едем в плюс до схода с флажка
  start_steer(wh, wh.step + deg_to_steps(CALIB_HALF_RANGE + CALIB_CLEARANCE_DEGREES),
              STEP_PULSE_PERIOD_US, OPTO_WATCH_CLEAR);
  wh.cal_state = CAL_EXIT_PLUS;
}

// ======================== СЕРИАЛ =========================================
// Serial.print of two long snapshots can block loop() for tens of ms and
// overflow the Mega's 64-byte RX buffer. Queue complete lines and pump only
// while hardware TX has space. Overflow drops a whole line, never a prefix.
static char tx_buf[1024];
static uint16_t tx_pos = 0, tx_len = 0;
void tx_pump() {
  while (tx_pos < tx_len && Serial.availableForWrite() > 0)
    Serial.write((uint8_t)tx_buf[tx_pos++]);
  if (tx_pos == tx_len) tx_pos = tx_len = 0;
}
bool tx_line(const char* text) {
  size_t n = strlen(text);
  if (tx_pos) {
    memmove(tx_buf, tx_buf + tx_pos, tx_len - tx_pos);
    tx_len -= tx_pos;
    tx_pos = 0;
  }
  if (!n || n > sizeof(tx_buf) - tx_len) return false;
  memcpy(tx_buf + tx_len, text, n);
  tx_len += n;
  tx_pump();
  return true;
}
void mnote(const char* module_name, const char* text) {
  char line[160];
  int n = module_name ? snprintf(line, sizeof(line), "# %s: %s\r\n", module_name, text)
                      : snprintf(line, sizeof(line), "# %s\r\n", text);
  if (n > 0 && n < (int)sizeof(line)) tx_line(line);
}

void wnote(Wheel& wh, const char* text) { mnote(wh.name, text); }

bool is_mine(const char* tok) {
  return tok && (strcasecmp(tok, w[0].name)==0 || strcasecmp(tok, w[1].name)==0 || strcasecmp(tok,"ALL")==0);
}

Wheel* wheel_for(const char* tok) {
  if (!tok) return nullptr;
  if (strcasecmp(tok, w[0].name) == 0) return &w[0];
  if (strcasecmp(tok, w[1].name) == 0) return &w[1];
  return nullptr;
}

// A wheel name belonging to the other USB board must never become a
// broadcast command or be interpreted as a numeric argument.
bool is_wheel_name(const char* token) {
  return token && (!strcasecmp(token, "FL") || !strcasecmp(token, "FR") ||
                   !strcasecmp(token, "RL") || !strcasecmp(token, "RR"));
}

// ---- телеметрия ----
void format_deg(int32_t step_from_zero, char* out, uint8_t cap) {
  float deg = steps_to_deg(step_from_zero);
  dtostrf(deg, 1, 2, out);
  // убрать незначащий ноль
  char* dot = strchr(out, '.');
  if (dot && dot[2] == '0') dot[2] = 0;
}

// CRC для @TLM считается по payload БЕЗ " crc=XXXX\r\n"
void send_tlm(Wheel& wh) {
  char line[TLM_LINE_CAPACITY];
  char deg_s[12], tgt_s[12];
  int32_t cur_step, tgt_step, enc_tick_delta;
  bool moving, calib_now, opto_hit;
  bool enc_ready, enc_mode_on, enc_hold_on;
  uint32_t edges;
  uint16_t rpm_x10;
  noInterrupts();
  cur_step = wh.step; tgt_step = wh.target_step;
  moving = wh.is_moving; calib_now = wh.calib_running;
  opto_hit = digitalRead(wh.opto_pin) == LOW;
  edges = wh.tach_edges; rpm_x10 = wh.rpm_x10;
  enc_ready = encoders_enabled_global && wh.enc_calibrated;
  enc_mode_on = wh.enc_mode;
  enc_hold_on = wh.enc_hold;
  enc_tick_delta = enc_ready ? (wh.enc_ticks - wh.enc_zero_ticks) : 0;
  interrupts();
  format_deg(cur_step - wh.zero_step, deg_s, sizeof(deg_s));
  format_deg(tgt_step - wh.zero_step, tgt_s, sizeof(tgt_s));
  int enc_c = (int32_t)((float)enc_tick_delta / (float)ENCODER_TICKS_PER_DEG * 100.0f);
  int n = snprintf(line, sizeof(line),
    "@TLM mod=%s deg=%s tgt=%s moving=%d cal=%d cycle=0 calib=%d opto=%d home=%s err=%u "
    "drive=%d fw=%u enc=%d em=%d eh=%d zfault=0 tach=0 dmax=%u sv=%u duty=%u "
    "sc_rpm=%u.%u sc_hz=%u sc_ppr=%u sc_count=%lu sc_recent=%u "
    "brake_id=%lu neutral_id=%lu neutral_lock=%u live_id=%lu live_seq=%lu t=%lu en=%ld",
    wh.name, deg_s, tgt_s, moving?1:0, wh.calibrated?1:0, calib_now?1:0, opto_hit?1:0,
    wh.calibrated ? (wh.homed_opto ? "opto" : "manual") : "none", (unsigned)wh.calib_error, (int)wh.drive_percent, (unsigned)FIRMWARE_PROTOCOL,
    enc_ready?1:0, enc_mode_on?1:0, enc_hold_on?1:0,
    (unsigned)DRIVE_MAX_PERCENT,
    (unsigned)wh.servo_value,
    (unsigned)((uint32_t)wh.servo_value * 1000UL / 180UL),
    (unsigned)(rpm_x10/10), (unsigned)(rpm_x10%10), (unsigned)wh.tach_hz,
    (unsigned)TACH_EDGES_PER_REV, (unsigned long)edges,
    (wh.tach_has_edge && (micros() - wh.tach_last_edge_us < TACH_MAX_SILENCE_US))?1:0,
    (unsigned long)wh.brake_id, (unsigned long)neutral_id, neutral_locked?1:0,
    (unsigned long)wh.live_id, (unsigned long)wh.live_seq, (unsigned long)millis(), (long)enc_c);
  if (n < 0 || n >= (int)sizeof(line)-10) return;
  uint16_t crc = crc16(line, n);
  snprintf(line + n, sizeof(line) - n, " crc=%04X\r\n", (unsigned)crc);
  tx_line(line);
}

void send_fast_tlm(Wheel& wh) {
  noInterrupts();
  int32_t cur = wh.step, tgt = wh.target_step;
  bool opto_hit = digitalRead(wh.opto_pin) == LOW;
  bool cal_now = wh.calib_running;
  bool enc_ready = encoders_enabled_global && wh.enc_calibrated;
  bool enc_on = wh.enc_mode;
  bool enc_h = wh.enc_hold;
  // Биты статуса совпадают по семантике с fw22+, но вместо pot* — enc*:
  //   0x2000 = em/eh поддерживаются (STATUS_ENC_MODE_SUPPORTED)
  //   0x1000 = enc_mode активен (em=1)
  //   0x80   = энкодер откалиброван и работает (enc=1)
  //   0x8000 = активное удержание по энкодеру (eh=1)
  //   0x20   = ноль по оптодатчику
  uint16_t status = 0x0040   // STATUS_V2
                  | 0x2000   // enc-mode поддерживается (аналог STATUS_POT_MODE_SUPPORTED)
                  | (wh.is_moving?0x01:0)
                  | (wh.calibrated?0x02:0)
                  | (cal_now?0x04:0)
                  | ((uint16_t)(wh.calib_error & 0x0F) << 8)
                  | (opto_hit?0x08:0)
                  | (enc_ready ? 0x80 : 0)
                  | (enc_on ? 0x1000 : 0)
                  | (wh.calibrated && wh.homed_opto ? 0x20 : 0)
                  | (enc_h ? 0x8000 : 0);
  uint32_t edges = wh.tach_edges;
  interrupts();
  int deg_c = (int32_t)(steps_to_deg(cur - wh.zero_step) * 100);
  int tgt_c = (int32_t)(steps_to_deg(tgt - wh.zero_step) * 100);
  // Роль в формате сервера: FL=1, FR=2, RL=3, RR=4.
  uint8_t role = (strcasecmp(wh.name,"FL")==0)?1
               : (strcasecmp(wh.name,"FR")==0)?2
               : (strcasecmp(wh.name,"RL")==0)?3 : 4;
  bool recent = wh.tach_has_edge && (micros() - wh.tach_last_edge_us < TACH_MAX_SILENCE_US);
  // en= — угол по энкодеру в сотых градуса (аналог pa= для потенциометра)
  int enc_c = 0;
  if (enc_ready) {
    int32_t delta;
    noInterrupts(); delta = wh.enc_ticks - wh.enc_zero_ticks; interrupts();
    enc_c = (int32_t)((float)delta / (float)ENCODER_TICKS_PER_DEG * 100.0f);
  } else {
    enc_c = (int32_t)(steps_to_deg(cur - wh.zero_step) * 100);  // запас: угол по шагам
  }
  // sv в @F — тоже 0..180 (угол сервы в старой шкале).
  // Кадр собирается в буфер, а не печатается по частям: сервер принимает @F
  // только с CRC16/Modbus в конце (parse_fast_wheel_line отбрасывает строку
  // без четырёхзначного контрольного суммы). Без CRC быстрый опрос 30 мс
  // молча отбрасывался целиком и сервер видел бы только @TLM раз в 200 мс.
  char line[160];
  int n = snprintf(line, sizeof(line),
      "@F %u %u %ld %ld %u %d %d %u %u %u %u %lu %u %lu %lu %u %lu %lu %lu %ld",
      (unsigned)FIRMWARE_PROTOCOL, (unsigned)role, (long)deg_c, (long)tgt_c,
      (unsigned)status, (int)wh.drive_percent, (int)DRIVE_MAX_PERCENT,
      (unsigned)wh.servo_value,
      (unsigned)wh.rpm_x10, (unsigned)wh.tach_hz, (unsigned)TACH_EDGES_PER_REV,
      (unsigned long)edges, (unsigned)(recent?1:0),
      (unsigned long)wh.brake_id, (unsigned long)neutral_id,
      (unsigned)(neutral_locked?1:0), (unsigned long)wh.live_id,
      (unsigned long)wh.live_seq, (unsigned long)millis(), (long)enc_c);
  if (n < 0 || n >= (int)sizeof(line) - 8) return;
  uint16_t crc = crc16(line, (uint16_t)n);
  snprintf(line + n, sizeof(line) - n, " %04X\r\n", (unsigned)crc);
  tx_line(line);
}

// ---- разбор команды ----
void exec_local(Wheel& wh, const char* cmd, const char* args); // ниже

// @C <ch1>|<ch2>|<board> <CRC16>. An empty slot is '-'. The board
// command is mutually exclusive with wheel commands. Verify the entire packet
// and both addresses before executing anything; never execute a partial frame.
void handle_line(char* line);

bool packet_integer(const char* text, long low, long high) {
  if (!text || !*text) return false;
  char* end = nullptr;
  long value = strtol(text, &end, 10);
  return end && !*end && value >= low && value <= high;
}
bool packet_angle(const char* text) {
  if (!text || !*text) return false;
  char* end = nullptr;
  float value = strtod(text, &end);
  return end && !*end && isfinite(value) && fabs(value) <= STEER_LIMIT_DEG;
}

bool valid_packet_command(const char* text, int channel) {
  if (strcmp(text, "-") == 0) return true;
  if (!*text || strlen(text) >= 80 || strchr(text, '|')) return false;
  char copy[80]; strcpy(copy, text);
  char* save = nullptr;
  char* cmd = strtok_r(copy, " \t", &save);
  char* a = strtok_r(nullptr, " \t", &save);
  if (!cmd || cmd[0] == '@') return false;
  if (channel < 2) {
    if (!a || strcasecmp(a, w[channel].name)) return false;
    a = strtok_r(nullptr, " \t", &save);
  } else if (is_wheel_name(a)) return false;
  char* b = strtok_r(nullptr, " \t", &save);
  char* c = strtok_r(nullptr, " \t", &save);
  char* d = strtok_r(nullptr, " \t", &save);
  char* extra = strtok_r(nullptr, " \t", &save);
  if (extra) return false;
  if (!strcasecmp(cmd,"w")) return a && !b &&
      (!strcasecmp(a,"zero") || !strcasecmp(a,"calib") || !strcasecmp(a,"k") || packet_angle(a));
  if (!strcasecmp(cmd,"t")) return packet_integer(a, -DRIVE_MAX_PERCENT, DRIVE_MAX_PERCENT) && !b;
  if (!strcasecmp(cmd,"v")) return packet_integer(a, 0, 150) && !c &&
      (!b || !strcasecmp(b,"f") || !strcasecmp(b,"b"));
  if (!strcasecmp(cmd,"u")) return channel < 2 && packet_integer(a, 0, 1) && !b;
  if (!strcasecmp(cmd,"j")) return packet_integer(a, 1, 2147483646L) &&
      packet_integer(b, 1, 2147483646L) && packet_integer(c, -DRIVE_MAX_PERCENT, DRIVE_MAX_PERCENT) &&
      strtol(c, nullptr, 10) != 0 && packet_angle(d);
  if (!strcasecmp(cmd,"b")) return (!a || packet_integer(a, 1, 2147483646L)) && !b;
  if (!strcasecmp(cmd,"zq") || !strcasecmp(cmd,"zc")) return packet_integer(a, 1, 2147483646L) && !b;
  if (!strcasecmp(cmd,"q")) return !a;
  if (channel < 2) return false;
  if (!strcasecmp(cmd,"em") || !strcasecmp(cmd,"eh") || !strcasecmp(cmd,"e"))
    return packet_integer(a, 0, 1) && !b;
  if (!strcasecmp(cmd,"s")) return a && !strcasecmp(a,"q") && !b;
  return (!strcasecmp(cmd,"e0") || !strcasecmp(cmd,"e1") || !strcasecmp(cmd,"k") ||
          !strcasecmp(cmd,"calib") || !strcasecmp(cmd,"z") || !strcasecmp(cmd,"zero") ||
          !strcasecmp(cmd,"n") || !strcasecmp(cmd,"p") || !strcmp(cmd,"?") ||
          !strcasecmp(cmd,"help")) && !a;
}

void handle_packet(char* line) {
  char* end = strrchr(line, ' ');
  if (!end || strlen(end + 1) != 4) return;
  for (char* p = end + 1; *p; ++p)
    if (!((*p >= '0' && *p <= '9') || (*p >= 'A' && *p <= 'F'))) return;
  uint16_t expected = (uint16_t)strtoul(end + 1, nullptr, 16);
  if (crc16(line, end - line) != expected) return;
  *end = 0;
  char* first = line + 3;
  char* divider1 = strchr(first, '|');
  if (!divider1) return;
  *divider1 = 0;
  char* second = divider1 + 1;
  char* divider2 = strchr(second, '|');
  if (!divider2 || strchr(divider2 + 1, '|')) return;
  *divider2 = 0;
  char* board = divider2 + 1;
  if (!valid_packet_command(first, 0) || !valid_packet_command(second, 1) ||
      !valid_packet_command(board, 2)) return;
  if (strcmp(board, "-") && (strcmp(first, "-") || strcmp(second, "-"))) return;
  if (strcmp(first, "-")) handle_line(first);
  if (strcmp(second, "-")) handle_line(second);
  if (strcmp(board, "-")) handle_line(board);
}

void handle_line(char* line) {
  if (strncmp(line, "@C ", 3) == 0) { handle_packet(line); return; }
  // разбить: команда + аргументы
  static char work[SERIAL_LINE_CAPACITY];
  strncpy(work, line, sizeof(work)-1);
  work[sizeof(work)-1] = 0;
  char* save = nullptr;
  char* cmd = strtok_r(work, " \t\r\n", &save);
  if (!cmd) return;

  // Human-readable help is queued too, so it cannot corrupt telemetry.
  if (strcasecmp(cmd, "?")==0 || strcasecmp(cmd,"help")==0 || strcasecmp(cmd,"p")==0) {
    mnote("MODULE", "w/t/v/u/j; b; k; q; e1; em; eh; fw35 packet protocol");
    return;
  }
  // e0/e1 — физически подключить/отключить энкодеры (прерывания).
  // Используйте e1 после установки KY-040; при e0 энкодер не опрашивается.
  // Принимаем и слитную форму «e1», и с пробелом «e 1»: docs/motor_modules_datasheet.md
  // и firmware/README.md оперируют именно «e1», а сервер шлёт его в слитном виде.
  if (strcasecmp(cmd,"e")==0 || strcasecmp(cmd,"e1")==0 || strcasecmp(cmd,"e0")==0) {
    char* a = strtok_r(nullptr," \t",&save);
    bool on = a ? (a[0]=='1') : (cmd[1]=='1');
    encoders_attach(on);
    encoders_enabled_global = on;
    // При выключении сбрасываем режимы доводки
    for (uint8_t i=0; i<2; ++i) {
      w[i].enc_mode = false;
      w[i].enc_hold = false;
      w[i].enc_calibrated = false;
      w[i].enc_feedback_pending = false;
      w[i].enc_zero_ticks = 0;
    }
    mnote("MODULE", on ? "энкодеры ON" : "энкодеры OFF");
    return;
  }
  // em 0|1 — режим доводки по энкодеру (работает только при e1).
  if (strcasecmp(cmd,"em")==0) {
    char* a = strtok_r(nullptr," \t",&save);
    if (!a || (a[0]!='0' && a[0]!='1')) { mnote(nullptr, "Шаблон: em 0|1"); return; }
    if (!encoders_enabled_global) { mnote(nullptr, "Сначала e1: энкодеры выключены"); return; }
    bool on = (a[0]=='1');
    for (uint8_t i=0; i<2; ++i) {
      w[i].enc_mode = on;
      w[i].enc_hold = false;
      w[i].enc_feedback_pending = false;
      if (!on) halt_steer(w[i]);
    }
    mnote("Энкодер", on ? "доводка ON" : "доводка OFF");
    return;
  }
  // eh 0|1 — активное непрерывное удержание по энкодеру
  if (strcasecmp(cmd,"eh")==0) {
    char* a = strtok_r(nullptr," \t",&save);
    if (!a || (a[0]!='0' && a[0]!='1')) { mnote(nullptr, "Шаблон: eh 0|1"); return; }
    if (!encoders_enabled_global) { mnote(nullptr, "Сначала e1"); return; }
    bool on = (a[0]=='1');
    for (uint8_t i=0; i<2; ++i) {
      if (on && !w[i].enc_mode) { mnote(nullptr, "Сначала em 1"); return; }
      w[i].enc_hold = on;
      w[i].enc_hold_target_step = w[i].target_step;
      w[i].enc_hold_check_ms = millis() + 200;
    }
    mnote("Энкодер", on ? "удержание ON" : "удержание OFF");
    return;
  }
  // b — тормоз (b [COL] [id]). Без COL — тормозит оба колеса на этом порту.
  if (strcasecmp(cmd,"b")==0) {
    char* a1 = strtok_r(nullptr," \t",&save);
    Wheel* target[2]; uint8_t nt = 0;
    uint32_t id = 0;
    if (a1) {
      bool col_match = false;
      for (uint8_t i=0; i<2; ++i) if (strcasecmp(a1, w[i].name)==0) { target[nt++]=&w[i]; col_match=true; }
      if (col_match) {
        char* id_s = strtok_r(nullptr," \t",&save);
        id = id_s ? strtoul(id_s,nullptr,10) : 0;
      } else {
        if (is_wheel_name(a1)) return;
        // Не имя колеса — значит это brake_id (как в «b 7»).
        id = strtoul(a1,nullptr,10);
        for (uint8_t i=0; i<2; ++i) target[nt++]=&w[i];
      }
    } else {
      for (uint8_t i=0; i<2; ++i) target[nt++]=&w[i];
    }
    for (uint8_t i=0; i<nt; ++i) {
      cancel_steering(*target[i]); set_drive(*target[i], 0);
      target[i]->brake_id = id;
      target[i]->brake_id_ms = millis();
    }
    if (nt == 2) {
      brake_seq = id;
      if (id) { neutral_id = 0; neutral_locked = false; }
    }
    return;
  }
  // z — останов (z [COL]); без COL — оба колеса.
  if (strcasecmp(cmd,"z")==0 || strcasecmp(cmd,"zero")==0) {
    char* a1 = strtok_r(nullptr," \t",&save);
    if (a1) {
      Wheel* wh = wheel_for(a1);
      if (wh) { cancel_steering(*wh); set_drive(*wh,0); return; }
      if (is_wheel_name(a1)) return;
    }
    for (uint8_t i=0; i<2; ++i) { cancel_steering(w[i]); set_drive(w[i],0); }
    return;
  }
  // Legacy neutral is only a STOP; it must not leave an unrecoverable lock.
  if (strcasecmp(cmd,"n")==0) {
    neutral_id = 0; neutral_locked = false;
    for (uint8_t i=0; i<2; ++i) { cancel_steering(w[i]); set_drive(w[i], 0); }
    return;
  }
  // s q — остановить руление
  if (strcasecmp(cmd,"s")==0) {
    char* a = strtok_r(nullptr," \t",&save);
    if (a && strcasecmp(a,"q")==0) {
      for (uint8_t i=0; i<2; ++i) cancel_steering(w[i]);
    }
    return;
  }
  // k — калибровка всех (оптодатчик). Сбрасывает и ноль энкодера: после
  // калибровки ноль шаговика переезжает на оптодатчик, старый ноль энкодера
  // недействителен.
  if (strcasecmp(cmd,"k")==0 || strcasecmp(cmd,"calib")==0) {
    for (uint8_t i=0; i<2; ++i) {
      w[i].calibrated = false;
      w[i].enc_calibrated = false;
      start_calibration(w[i]);
    }
    wnote(w[0], "Калибровка запущена");
    return;
  }
  // q — ноль энкодера только после калибровки руля и при em=1.
  // Ручной ноль шаговика задаётся отдельно командой w <колесо> zero.
  if (strcasecmp(cmd,"q")==0) {
    Wheel* tgt = nullptr;
    char* a1 = strtok_r(nullptr," \t",&save);
    if (a1) tgt = wheel_for(a1);
    if (a1 && !tgt) return;
    Wheel* list[2]; uint8_t n = 0;
    if (tgt) list[n++]=tgt;
    else { list[n++]=&w[0]; list[n++]=&w[1]; }
    for (uint8_t i=0;i<n;++i) {
      Wheel& wh = *list[i];
      if (wh.calib_running) { wnote(wh, "сначала дождитесь калибровки"); continue; }
      if (encoders_enabled_global && wh.enc_mode && wh.calibrated) {
        enc_calibrate_zero(wh);
        wnote(wh, "ноль энкодера задан");
      } else {
        wnote(wh, "q требует включённый режим энкодера и оптический ноль");
      }
    }
    return;
  }

  // Команды с опциональным именем колеса: w, t, v, u, j
  Wheel* target = nullptr;
  char* arg1 = strtok_r(nullptr," \t",&save);
  if (arg1) {
    target = wheel_for(arg1);
    if (!target && is_wheel_name(arg1)) return;
    if (target) arg1 = strtok_r(nullptr," \t",&save); // имя колеса съели
  }
  if (strcasecmp(cmd,"w")==0) {
    if (strtok_r(nullptr," \t",&save)) return;
    if (target) { exec_local(*target,"w",arg1?arg1:""); return; }
    // Без имени — локальная команда w (в старой прошивке это свой модуль).
    // Но у нас два модуля — без имени применяем к обоим.
    for (uint8_t i=0; i<2; ++i) exec_local(w[i],"w",arg1?arg1:"");
    return;
  }
  if (strcasecmp(cmd,"t")==0) {
    char* extra = strtok_r(nullptr," \t",&save);
    const char* value = extra ? "" : (arg1 ? arg1 : "");
    if (target) { exec_local(*target, "t", value); return; }
    for (uint8_t i=0; i<2; ++i) exec_local(w[i], "t", value);
    return;
  }
  if (strcasecmp(cmd,"v")==0) {
    char* dir = strtok_r(nullptr," \t",&save);
    char* extra = strtok_r(nullptr," \t",&save);
    char* end = nullptr;
    long value = arg1 ? strtol(arg1, &end, 10) : -1;
    bool valid = arg1 && *arg1 && end && !*end && value >= 0 && value <= 150 &&
                 !extra && (!dir || !strcasecmp(dir,"f") || !strcasecmp(dir,"b"));
    bool forward = !dir || !strcasecmp(dir,"f");
    if (target) {
      if (valid) set_direct_drive(*target, (uint8_t)value, forward);
      else set_drive(*target, 0);
    } else {
      for (uint8_t i=0; i<2; ++i) {
        if (valid) set_direct_drive(w[i], (uint8_t)value, forward);
        else set_drive(w[i], 0);
      }
    }
    return;
  }
  if (strcasecmp(cmd,"u")==0) {
    if (target && arg1 && (!strcmp(arg1, "0") || !strcmp(arg1, "1")) &&
        !strtok_r(nullptr," \t",&save)) {
      bool unlock = arg1[0]=='1';
      freewheel(*target, unlock);
      wnote(*target, unlock ? "свободен" : "заблокирован");
    }
    return;
  }
  // This board has no durable full-zero storage protocol.  Never pretend
  // that zq/zc saved an offset or start unexpected calibration instead.
  if (strcasecmp(cmd,"zq")==0 || strcasecmp(cmd,"zc")==0) {
    Wheel* tgt = target;
    char* id_s = arg1;
    long id = id_s ? atol(id_s) : 0;
    if (id > 0 && id < 2147483647L) {
      Wheel* list[2]; uint8_t n = 0;
      if (tgt) list[n++]=tgt;
      else { list[n++]=&w[0]; list[n++]=&w[1]; }
      for (uint8_t i=0;i<n;++i) {
        // Роль: FL=1, FR=2, RL=3, RR=4 (как в MODULE_NAMES сервера).
        uint8_t role = (strcasecmp(list[i]->name,"FL")==0)?1
                     : (strcasecmp(list[i]->name,"FR")==0)?2
                     : (strcasecmp(list[i]->name,"RL")==0)?3 : 4;
        char line[96];
        int32_t sfz = 0;
        int m = snprintf(line, sizeof(line),
            "@Z %u %u %ld %d %ld %ld",
            (unsigned)FIRMWARE_PROTOCOL, role, id,
            6 /* storage/operation unsupported: fail closed */,
            (long)sfz,
            (long)sfz);
        if (m > 0 && m < (int)sizeof(line)-8) {
          uint16_t crc = crc16(line, m);
          snprintf(line + m, sizeof(line) - m, " %04X\r\n", (unsigned)crc);
          tx_line(line);
        }
      }
    }
    return;
  }
  // Live heartbeats may only resume from a recent tagged STOP.  An old or
  // reordered packet cannot reactivate a wheel after STOP or watchdog.
  if (strcasecmp(cmd,"j")==0) {
    char* bid_s = arg1;
    char* seq_s = strtok_r(nullptr," \t",&save);
    char* pct_s = strtok_r(nullptr," \t",&save);
    char* ang_s = strtok_r(nullptr," \t",&save);
    char* extra = strtok_r(nullptr," \t",&save);
    char *be=nullptr, *se=nullptr, *pe=nullptr, *ae=nullptr;
    long bid = bid_s ? strtol(bid_s, &be, 10) : 0;
    long seq = seq_s ? strtol(seq_s, &se, 10) : 0;
    long pct = pct_s ? strtol(pct_s, &pe, 10) : 0;
    float ang = ang_s ? strtod(ang_s, &ae) : 0;
    bool valid = bid_s && *bid_s && be && !*be && bid > 0 && bid < 2147483647L &&
                 seq_s && *seq_s && se && !*se && seq > 0 && seq < 2147483647L &&
                 pct_s && *pct_s && pe && !*pe && pct &&
                 pct >= -DRIVE_MAX_PERCENT && pct <= DRIVE_MAX_PERCENT &&
                 ang_s && *ang_s && ae && !*ae && isfinite(ang) && fabs(ang) <= STEER_LIMIT_DEG && !extra;
    Wheel* list[2] = {target, target};
    uint8_t n = 1;
    if (!target) { list[0]=&w[0]; list[1]=&w[1]; n=2; }
    for (uint8_t i=0; i<n; ++i) {
      Wheel& wh = *list[i];
      if (!valid || !wh.calibrated || wh.calib_running) {
        cancel_steering(wh); set_drive(wh, 0); continue;
      }
      if (!wh.live_id) {
        int32_t pos; noInterrupts(); pos = wh.step; interrupts();
        if (wh.brake_id != (uint32_t)bid || millis() - wh.brake_id_ms > 6000UL ||
            wh.drive_percent || wh.is_moving ||
            (wh.enc_mode && wh.enc_calibrated && wh.enc_feedback_pending) ||
            labs((long)(wh.zero_step + deg_to_steps(ang) - pos)) > deg_to_steps(1.5f)) {
          cancel_steering(wh); set_drive(wh, 0); continue;
        }
        wh.live_id = (uint32_t)bid;
      } else {
        if (wh.live_id != (uint32_t)bid || millis() - wh.last_drive_ms > DRIVE_HEARTBEAT_MS ||
            !wh.drive_percent || ((pct > 0) != (wh.drive_percent > 0))) {
          cancel_steering(wh); set_drive(wh, 0); continue;
        }
        if ((uint32_t)seq <= wh.live_seq) continue;
      }
      wh.live_seq = (uint32_t)seq;
      int32_t desired = wh.zero_step + deg_to_steps(ang);
      if (desired != wh.target_step) steer_deg(wh, ang);
      set_drive(wh, (int)pct);
    }
    return;
  }
}

void exec_local(Wheel& wh, const char* cmd, const char* args) {
  if (strcasecmp(cmd,"w")==0) {
    if (!args || !*args) return;
    if (strcasecmp(args,"zero")==0) { set_zero_here(wh); wnote(wh, "ноль задан"); return; }
    if (strcasecmp(args,"calib")==0 || strcasecmp(args,"k")==0) {
      wh.calibrated = false; wh.enc_calibrated = false; start_calibration(wh); return;
    }
    char* end = nullptr;
    float deg = strtod(args, &end);
    if (!end || *end || !isfinite(deg) || fabs(deg) > STEER_LIMIT_DEG) return;
    steer_deg(wh, deg);
    return;
  }
  if (strcasecmp(cmd,"t")==0) {
    wh.live_id = 0; wh.live_seq = 0;
    char* end = nullptr;
    long pct = args && *args ? strtol(args, &end, 10) : 0;
    if (!args || !*args || !end || *end || pct < -DRIVE_MAX_PERCENT || pct > DRIVE_MAX_PERCENT) {
      set_drive(wh, 0);
      return;
    }
    set_drive(wh, (int)pct);
    return;
  }
}

// ======================== СЕРВИСНЫЕ ЗАДАЧИ =================================
void update_tach() {
  for (uint8_t i=0; i<2; ++i) {
    Wheel& wh = w[i];
    noInterrupts();
    uint32_t sum = wh.tach_sum_us; uint16_t cnt = wh.tach_count;
    wh.tach_sum_us = 0; wh.tach_count = 0;
    interrupts();
    if (cnt && sum)
      wh.rpm_x10 = (uint16_t)((60000000UL * (uint32_t)cnt + (uint64_t)TACH_EDGES_PER_REV*sum/2)
                              / ((uint64_t)TACH_EDGES_PER_REV * sum));
    else wh.rpm_x10 = 0;
    // tach_hz — грубая оценка
    wh.tach_hz = (uint16_t)((uint32_t)wh.rpm_x10 * (uint32_t)TACH_EDGES_PER_REV / 600);
  }
}

void check_watchdog() {
  uint32_t now = millis();
  for (uint8_t i=0; i<2; ++i) {
    if (w[i].drive_percent != 0 && now - w[i].last_drive_ms > DRIVE_HEARTBEAT_MS) {
      if (w[i].live_id) cancel_steering(w[i]);
      set_drive(w[i], 0);
    }
  }
}

// ======================== SETUP / LOOP ====================================
void setup() {
  // Заполняем структуры колёс (пины, имена, нулевые состояния) до настройки железа.
  init_wheels();
  // выходы
  const int outs[] = { W1_STEP_PUL,W1_STEP_DIR,W1_STEP_ENA,W2_STEP_PUL,W2_STEP_DIR,W2_STEP_ENA,
                       W1_BLDC_DIR,W1_BLDC_BRAKE,W2_BLDC_DIR,W2_BLDC_BRAKE };
  for (uint8_t i=0; i<sizeof(outs) / sizeof(outs[0]); ++i) { pinMode(outs[i],OUTPUT); digitalWrite(outs[i],LOW); }
  digitalWrite(W1_BLDC_BRAKE, BLDC_BRAKE_ACTIVE);
  digitalWrite(W2_BLDC_BRAKE, BLDC_BRAKE_ACTIVE);
  // входы с подтяжкой
  const int ins[] = { W1_OPTO,W2_OPTO,W1_BLDC_SC,W2_BLDC_SC };
  for (uint8_t i=0; i<sizeof(ins) / sizeof(ins[0]); ++i) pinMode(ins[i], INPUT_PULLUP);
  // servo
  w[0].servo.attach(W1_BLDC_PWM); w[1].servo.attach(W2_BLDC_PWM);
  w[0].servo.writeMicroseconds(BLDC_NEUTRAL_US); w[1].servo.writeMicroseconds(BLDC_NEUTRAL_US);
  w[0].servo_us = BLDC_NEUTRAL_US; w[1].servo_us = BLDC_NEUTRAL_US;

  // Timer2 на 20 кГц
  TCCR2A = (1<<WGM21); TCCR2B = (1<<CS21);
  OCR2A = 99;  // 16 MHz / 8 / (99+1) = 20 кГц, тик 50 мкс
  TCNT2 = 0; TIMSK2 |= (1<<OCIE2A);

  attachInterrupt(digitalPinToInterrupt(W1_BLDC_SC), tach0ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(W2_BLDC_SC), tach1ISR, CHANGE);
  // Пины энкодеров настраиваем на вход, но прерывания навешиваем только по e1.
  pinMode(W1_ENC_CLK, INPUT_PULLUP); pinMode(W1_ENC_DT, INPUT_PULLUP);
  pinMode(W2_ENC_CLK, INPUT_PULLUP); pinMode(W2_ENC_DT, INPUT_PULLUP);
  w[0].enc_last_clk = digitalRead(W1_ENC_CLK); w[0].enc_last_dt = digitalRead(W1_ENC_DT);
  w[1].enc_last_clk = digitalRead(W2_ENC_CLK); w[1].enc_last_dt = digitalRead(W2_ENC_DT);
  encoders_enabled_global = false;

  Serial.begin(SERIAL_BAUD);
  Serial.print(F("--- MODULE "));
  Serial.print(MODULE_TYPE==FRONT ? "FRONT" : "REAR");
  Serial.print(F(" (")); Serial.print(w[0].name); Serial.print('+'); Serial.print(w[1].name);
  Serial.print(F(") fw")); Serial.print(FIRMWARE_PROTOCOL);
  Serial.println(F(" dual USB 115200; k — калибровка ---"));
  last_fast_tlm_ms = last_full_tlm_ms = last_tach_sample_ms = millis();
}

void loop() {
  uint32_t now = millis();

  // чтение сериал
  // A truncated or overlong command must never become a valid prefix or tail.
  if (serial_len > 0 && now - serial_last_ms > SERIAL_LINE_TIMEOUT_MS) {
    serial_len = 0;
    serial_discard = true;
  }
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch=='\n' || ch=='\r') {
      if (!serial_discard && serial_len>0) {
        serial_buf[serial_len]=0;
        // Only a checked packet may move a fw34 board. Unchecked emergency
        // STOP remains available for older controllers and service recovery.
        char* line = (char*)serial_buf;
        if (strncmp(line, "@C ", 3) == 0 || strcmp(line, "b") == 0 || strcmp(line, "s q") == 0)
          handle_line(line);
      }
      serial_len=0;
      serial_discard=false;
    } else if (!serial_discard) {
      if (serial_len < sizeof(serial_buf)-1) serial_buf[serial_len++] = ch;
      else { serial_len = 0; serial_discard = true; }
    }
    serial_last_ms = now;
  }

  tx_pump();
  check_watchdog();

  // калибровка
  for (uint8_t i=0; i<2; ++i) calibrate_tick(w[i]);

  // коррекция по энкодеру
  for (uint8_t i=0; i<2; ++i) enc_tick(w[i]);

  // тахометр
  if (now - last_tach_sample_ms > TACH_SAMPLE_PERIOD_MS) {
    last_tach_sample_ms = now;
    update_tach();
  }

  // быстрая телеметрия
  if (now - last_fast_tlm_ms >= FAST_TELEMETRY_PERIOD_MS) {
    last_fast_tlm_ms = now;
    send_fast_tlm(w[0]); send_fast_tlm(w[1]);
  }
  // полная телеметрия
  if (now - last_full_tlm_ms >= FULL_TELEMETRY_PERIOD_MS) {
    last_full_tlm_ms = now;
    send_tlm(w[0]); send_tlm(w[1]);
  }
}
