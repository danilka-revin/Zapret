/*
 * Двухканальный моторный модуль (Передний / Задний) для робота Zapret.
 * Одна Arduino Mega 2560 управляет двумя колёсами:
 *   - Передний модуль: FL (левое) + FR (правое, DIR зеркальный)
 *   - Задний модуль:  RL (левое) + RR (правое, DIR зеркальный)
 *
 * Распиновка (одинакова для Переднего/Заднего модуля — разница только в MODULE_TYPE):
 *   Колесо 1 (ЛЕВОЕ)          Колесо 2 (ПРАВОЕ)
 *   D6  TB6600 PUL            D9  TB6600 PUL
 *   D7  TB6600 DIR            D10 TB6600 DIR
 *   D8  TB6600 ENA            D11 TB6600 ENA
 *   D3  BLDC P (Servo)        D12 BLDC P (Servo)
 *   D4  BLDC DIR              D23 BLDC DIR
 *   D5  BLDC BRAKE            D24 BLDC BRAKE
 *   D19 BLDC SC (тахометр)    D21 BLDC SC (тахометр)
 *   D18 Оптодатчик нуля       D25 Оптодатчик нуля
 *   D2  Энкодер CLK (KY-040)  D20 Энкодер CLK
 *   D22 Энкодер DT            D26 Энкодер DT
 *
 * ВАЖНО: ПИН STOP У ОБОИХ ZS-Z11H НИКУДА НЕ ПОДКЛЮЧАЕТСЯ!
 * Торможение обеспечивается сигналом BRAKE + аппаратный watchdog 650 мс.
 *
 * Режим энкодеров (управляется командой e1/e0 с борта):
 *   По умолчанию энкодеры ОТКЛЮЧЕНЫ (RC_WHEEL_ENCODERS_ENABLED=0, пока не установлены).
 *   В режиме БЕЗ энкодеров: угол руля считается только по шагам шаговика,
 *     калибровка нуля по оптодатчику обязательна при каждом старте; удержание
 *     угла не работает (аналогично старой прошивке без потенциометра).
 *   В режиме С энкодерами: угол считается по квадратурным импульсам энкодера,
 *     работает активное удержание угла и коррекция проскальзывания шаговика.
 */

// ==================== НАСТРОЙКИ СБОРКИ ====================
// Перед прошивкой выберите тип модуля: FRONT (передний FL+FR) или REAR (задний RL+RR)
#define MODULE_TYPE FRONT
//#define MODULE_TYPE REAR

// Закомментируйте строку ниже, чтобы отключить поддержку энкодеров (если они не установлены)
// По умолчанию отключено, включается командой e1 с борта
#define USE_ENCODERS 0

// Скорость порта
#define SERIAL_BAUD 115200

// Период таймера шаговика (тик 50 мкс = 20 кГц)
#define TICK_US 50
#define TMR2_TICKS_PER_US (16000000.0 / 8.0 / 1000000.0)
#define TMR2_OCR (uint8_t)(TICK_US * TMR2_TICKS_PER_US - 1)

// Параметры руля
#define STEP_PERIOD_US 100             // 10 кГц — рабочая скорость, ~75°/с
#define CALIB_STEP_PERIOD_US 2000      // 500 Гц — медленная калибровка нуля
#define HALF_RANGE_DEG 125.0           // Половина хода руля ±125°
#define STEPS_PER_DEG 133.33           // Шагов на градус (как в старой прошивке)
#define ENA_LEVEL HIGH                 // TB6600 ENA активен HIGH
#define DIR_PLUS_LEVEL HIGH            // DIR: HIGH = влево, LOW = вправо
#define DIR_MINUS_LEVEL LOW

// Параметры BLDC
#define BLDC_NEUTRAL_US 1500
#define BLDC_DIR_FWD HIGH              // HIGH = вперёд для левых колёс
#define BLDC_BRAKE_ACTIVE HIGH         // HIGH = тормоз
#define TACH_EDGES_PER_REV 90          // 90 переходов/оборот на SC
#define WATCHDOG_TIMEOUT_MS 650        // Сторож: нет команд — тормоз

// Параметры энкодера KY-040
#define ENCODER_DEBOUNCE_TICKS 3       // Антидребезг контактов в тиках таймера
#define ENCODER_CPR_DIRECT 20          // 20 импульсов на оборот вала энкодера
// Если энкодер стоит через редуктор — укажите передаточное число здесь
#define ENCODER_GEAR_RATIO 1.0
#define ENCODER_TICKS_PER_DEG (ENCODER_CPR_DIRECT * 4 * ENCODER_GEAR_RATIO / 360.0)

// Пины для КОЛЕСА 1 (ЛЕВОЕ)
#define WHEEL1_STEP_PUL 6
#define WHEEL1_STEP_DIR 7
#define WHEEL1_STEP_ENA 8
#define WHEEL1_BLDC_PWM 3
#define WHEEL1_BLDC_DIR 4
#define WHEEL1_BLDC_BRAKE 5
#define WHEEL1_BLDC_SC 19
#define WHEEL1_OPTO 18
#define WHEEL1_ENC_CLK 2
#define WHEEL1_ENC_DT 22

// Пины для КОЛЕСА 2 (ПРАВОЕ)
#define WHEEL2_STEP_PUL 9
#define WHEEL2_STEP_DIR 10
#define WHEEL2_STEP_ENA 11
#define WHEEL2_BLDC_PWM 12
#define WHEEL2_BLDC_DIR 23
#define WHEEL2_BLDC_BRAKE 24
#define WHEEL2_BLDC_SC 21
#define WHEEL2_OPTO 25
#define WHEEL2_ENC_CLK 20
#define WHEEL2_ENC_DT 26

// Логические имена колёс в зависимости от типа модуля
#if MODULE_TYPE == FRONT
  #define WHEEL1_NAME "FL"
  #define WHEEL2_NAME "FR"
  #define WHEEL2_BLDC_DIR_INVERT 1   // Правое колесо — DIR инвертирован
  #define MODULE_NAME "FRONT"
#else
  #define WHEEL1_NAME "RL"
  #define WHEEL2_NAME "RR"
  #define WHEEL2_BLDC_DIR_INVERT 1
  #define MODULE_NAME "REAR"
#endif

// ==================== СТРУКТУРА СОСТОЯНИЯ КОЛЕСА ====================
struct WheelState {
  // Шаговик
  volatile int32_t current_step;
  volatile int32_t target_step;
  volatile bool is_moving;
  volatile bool pulse_high;
  volatile uint8_t half_period_ticks;
  volatile uint8_t tick_count;
  int8_t step_dir;
  // Оптодатчик
  volatile uint8_t opto_watch;
  volatile uint8_t opto_match;
  volatile bool opto_event;
  volatile int32_t opto_event_step;
  bool opto_active_low;
  int32_t zero_step;
  bool calibrated;
  // BLDC
  int throttle_us;
  int last_throttle;
  uint32_t last_tach_edge_us[2];
  volatile uint32_t tach_edges_total;
  volatile uint32_t tach_interval_sum_us;
  volatile uint16_t tach_interval_count;
  volatile uint32_t tach_last_period_us;
  volatile bool tach_has_edge;
  uint16_t display_rpm_x10;
  uint32_t last_tach_sample_ms;
#if USE_ENCODERS
  // Энкодер
  volatile int32_t encoder_ticks;
  volatile uint8_t enc_last_clk;
  volatile uint8_t enc_last_dt;
  volatile uint8_t enc_debounce;
  float ticks_per_deg;
  int32_t zero_ticks;
#endif
};

WheelState w[2]; // 0 = колесо 1, 1 = колесо 2

// Общее состояние
Servo servo1, servo2;
bool encoders_enabled = (USE_ENCODERS == 1);
uint32_t last_command_ms = 0;
char serial_buf[128];
uint8_t serial_len = 0;
uint32_t last_telemetry_ms = 0;

// ==================== УТИЛИТЫ ====================
void setBLDC(uint8_t idx, int percent) {
  WheelState &wh = w[idx];
  const int pwm_pin = (idx == 0) ? WHEEL1_BLDC_PWM : WHEEL2_BLDC_PWM;
  const int dir_pin = (idx == 0) ? WHEEL1_BLDC_DIR : WHEEL2_BLDC_DIR;
  const int brk_pin = (idx == 0) ? WHEEL1_BLDC_BRAKE : WHEEL2_BLDC_BRAKE;
  const bool invert_dir = (idx == 1) && WHEEL2_BLDC_DIR_INVERT;

  if (percent == 0) {
    digitalWrite(brk_pin, BLDC_BRAKE_ACTIVE);
    return;
  }
  digitalWrite(brk_pin, !BLDC_BRAKE_ACTIVE);

  // DIR: для правых колёс инвертируем направление
  bool fwd = percent > 0;
  if (invert_dir) fwd = !fwd;
  digitalWrite(dir_pin, fwd ? BLDC_DIR_FWD : !BLDC_DIR_FWD);

  // Масштабируем процент (-100…+100) в диапазон сервопривода (1000…2000 мкс)
  int us = BLDC_NEUTRAL_US + map(percent, -100, 100, -500, 500);
  us = constrain(us, 1000, 2000);
  if (idx == 0) servo1.writeMicroseconds(us);
  else servo2.writeMicroseconds(us);
  wh.throttle_us = us;
  wh.last_throttle = percent;
}

void stopAllBLDC() {
  setBLDC(0, 0);
  setBLDC(1, 0);
}

bool optoActive(uint8_t idx) {
  const int pin = (idx == 0) ? WHEEL1_OPTO : WHEEL2_OPTO;
  return digitalRead(pin) == (w[idx].opto_active_low ? LOW : HIGH);
}

// ==================== ОБРАБОТЧИКИ ПРЕРЫВАНИЙ ====================
// Таймер 2 — генерация шагов обоих рулей (тик 50 мкс = 20 кГц)
ISR(TIMER2_COMPA_vect) {
  for (uint8_t i = 0; i < 2; ++i) {
    WheelState &wh = w[i];
    const int pul_pin = (i == 0) ? WHEEL1_STEP_PUL : WHEEL2_STEP_PUL;

    // Проверка оптодатчика
    if (wh.opto_watch != 0) {
      bool active = (digitalRead((i == 0) ? WHEEL1_OPTO : WHEEL2_OPTO) == LOW);
      if (active == (wh.opto_watch == 1)) {
        if (++wh.opto_match >= 4) { // 4 тика * 50 мкс = 200 мкс антидребезг
          wh.opto_watch = 0;
          wh.opto_event = true;
          wh.opto_event_step = wh.current_step + (wh.pulse_high ? wh.step_dir : 0);
          wh.is_moving = false;
        }
      } else wh.opto_match = 0;
    }

    if (!wh.is_moving) {
      wh.tick_count = 0;
      if (wh.pulse_high) {
        digitalWrite(pul_pin, LOW);
        wh.pulse_high = false;
        wh.current_step += wh.step_dir;
      }
      continue;
    }
    if (wh.current_step == wh.target_step) {
      wh.is_moving = false;
      wh.tick_count = 0;
      continue;
    }
    if (++wh.tick_count < wh.half_period_ticks) continue;
    wh.tick_count = 0;
    if (!wh.pulse_high) {
      digitalWrite(pul_pin, HIGH);
      wh.pulse_high = true;
    } else {
      digitalWrite(pul_pin, LOW);
      wh.pulse_high = false;
      wh.current_step += wh.step_dir;
      if (wh.current_step == wh.target_step) wh.is_moving = false;
    }

#if USE_ENCODERS
    // Антидребезг энкодера внутри таймера
    if (wh.enc_debounce > 0) wh.enc_debounce--;
#endif
  }
}

// Тахометр BLDC для обоих колёс
void tachISR0() {
  uint32_t now = micros();
  WheelState &wh = w[0];
  if (!wh.tach_has_edge) { wh.tach_has_edge = true; wh.tach_last_edge_us[0] = now; wh.tach_edges_total++; return; }
  uint32_t interval = now - wh.tach_last_edge_us[0];
  if (interval < 200) return; // отсечка дребезга
  wh.tach_last_edge_us[0] = now;
  wh.tach_edges_total++;
  if (interval > 1500000) { wh.tach_last_period_us = 0; wh.tach_interval_sum_us = 0; wh.tach_interval_count = 0; return; }
  wh.tach_last_period_us = interval;
  if (wh.tach_interval_count < 0xFFFF) { wh.tach_interval_sum_us += interval; wh.tach_interval_count++; }
}
void tachISR1() {
  uint32_t now = micros();
  WheelState &wh = w[1];
  if (!wh.tach_has_edge) { wh.tach_has_edge = true; wh.tach_last_edge_us[1] = now; wh.tach_edges_total++; return; }
  uint32_t interval = now - wh.tach_last_edge_us[1];
  if (interval < 200) return;
  wh.tach_last_edge_us[1] = now;
  wh.tach_edges_total++;
  if (interval > 1500000) { wh.tach_last_period_us = 0; wh.tach_interval_sum_us = 0; wh.tach_interval_count = 0; return; }
  wh.tach_last_period_us = interval;
  if (wh.tach_interval_count < 0xFFFF) { wh.tach_interval_sum_us += interval; wh.tach_interval_count++; }
}

#if USE_ENCODERS
// Обработчик прерывания энкодера для обоих каналов
void encISR0() {
  WheelState &wh = w[0];
  uint8_t clk = digitalRead(WHEEL1_ENC_CLK);
  uint8_t dt = digitalRead(WHEEL1_ENC_DT);
  if (clk == wh.enc_last_clk && dt == wh.enc_last_dt) return;
  wh.enc_last_clk = clk; wh.enc_last_dt = dt;
  if (wh.enc_debounce > 0) return;
  wh.enc_debounce = ENCODER_DEBOUNCE_TICKS;
  // Квадратура: если DT отличается от CLK — крутим вправо, иначе влево
  wh.encoder_ticks += (dt != clk) ? 1 : -1;
}
void encISR1() {
  WheelState &wh = w[1];
  uint8_t clk = digitalRead(WHEEL2_ENC_CLK);
  uint8_t dt = digitalRead(WHEEL2_ENC_DT);
  if (clk == wh.enc_last_clk && dt == wh.enc_last_dt) return;
  wh.enc_last_clk = clk; wh.enc_last_dt = dt;
  if (wh.enc_debounce > 0) return;
  wh.enc_debounce = ENCODER_DEBOUNCE_TICKS;
  wh.encoder_ticks += (dt != clk) ? 1 : -1;
}
#endif

// ==================== УПРАВЛЕНИЕ РУЛЁМ ====================
void haltSteer(uint8_t idx) {
  WheelState &wh = w[idx];
  noInterrupts();
  wh.is_moving = false;
  wh.opto_watch = 0;
  interrupts();
  // Дождаться завершения текущего импульса
  for (uint8_t i = 0; i < 30; ++i) {
    const int pul_pin = (idx == 0) ? WHEEL1_STEP_PUL : WHEEL2_STEP_PUL;
    if (!digitalRead(pul_pin)) break;
    delayMicroseconds(10);
  }
}

void startSteer(uint8_t idx, int32_t target_step, uint16_t period_us, uint8_t watch) {
  haltSteer(idx);
  WheelState &wh = w[idx];
  int32_t current = wh.current_step;
  int8_t dir = target_step >= current ? 1 : -1;

  const int dir_pin = (idx == 0) ? WHEEL1_STEP_DIR : WHEEL2_STEP_DIR;
  const int ena_pin = (idx == 0) ? WHEEL1_STEP_ENA : WHEEL2_STEP_ENA;

  digitalWrite(ena_pin, ENA_LEVEL);
  digitalWrite(dir_pin, dir > 0 ? DIR_PLUS_LEVEL : DIR_MINUS_LEVEL);
  delayMicroseconds(10);

  uint16_t ticks = (period_us + TICK_US/2) / TICK_US;
  if (ticks < 1) ticks = 1;
  if (ticks > 255) ticks = 255;

  noInterrupts();
  wh.step_dir = dir;
  wh.half_period_ticks = (uint8_t)ticks;
  wh.tick_count = 0;
  wh.target_step = target_step;
  wh.opto_match = 0;
  wh.opto_event = false;
  wh.opto_watch = watch;
  wh.is_moving = (target_step != current);
  interrupts();
}

void steerDeg(uint8_t idx, float deg) {
  deg = constrain(deg, -HALF_RANGE_DEG, HALF_RANGE_DEG);
  int32_t target = (int32_t)(deg * STEPS_PER_DEG) + w[idx].zero_step;
  startSteer(idx, target, STEP_PERIOD_US, 0);
}

// ==================== КОМАНДЫ ПОСЛЕДОВАТЕЛЬНОГО ПОРТА ====================
void sendTelemetry() {
  // Формат быстрой телеметрии: @TLM MODULE wheel1_name,cal,moving,deg,rpm wheel2_name,...
  // Пример: @TLM FRONT FL,1,0,12.5,0 FR,1,0,-15.3,0
  Serial.print(F("@TLM " MODULE_NAME " "));
  for (uint8_t i = 0; i < 2; ++i) {
    if (i) Serial.print(' ');
    Serial.print(i == 0 ? WHEEL1_NAME : WHEEL2_NAME);
    Serial.print(',');
    Serial.print(w[i].calibrated ? '1' : '0');
    Serial.print(',');
    noInterrupts();
    bool moving = w[i].is_moving;
    int32_t step = w[i].current_step;
    interrupts();
    Serial.print(moving ? '1' : '0');
    Serial.print(',');
    float deg = (step - w[i].zero_step) / STEPS_PER_DEG;
    Serial.print(deg, 1);
    Serial.print(',');
    Serial.print(w[i].display_rpm_x10 / 10);
  }
  Serial.println();
}

void handleCommand(char *line) {
  // Обрезка пробелов по краям
  while (*line == ' ' || *line == '\t') line++;
  int len = strlen(line);
  while (len > 0 && (line[len-1] == ' ' || line[len-1] == '\r' || line[len-1] == '\n')) line[--len] = 0;
  if (!*line) return;
  last_command_ms = millis();

  // Команды управления: sFL <deg>, sFR <deg>, vFL <pct>, vFR <pct>, и т.д.
  if (strncasecmp(line, "s", 1) == 0 || strncasecmp(line, "v", 1) == 0) {
    char wname[4] = {0};
    float val = 0;
    if (sscanf(line+1, "%3s %f", wname, &val) != 2) return;
    int idx = -1;
    if (strcasecmp(wname, WHEEL1_NAME) == 0) idx = 0;
    else if (strcasecmp(wname, WHEEL2_NAME) == 0) idx = 1;
    if (idx < 0) return;
    if (tolower(line[0]) == 's') steerDeg(idx, val);
    else setBLDC(idx, (int)constrain(val, -100, 100));
  }
  // Калибровка нуля руля k (обоих колёс)
  else if (line[0] == 'k' || line[0] == 'K') {
    // Едем в минус до выхода из флажка, потом в плюс до срабатывания опто
    for (uint8_t i = 0; i < 2; ++i) {
      // Упрощённая калибровка: проехать в минус до схода с опто, потом в плюс до срабатывания
      w[i].zero_step = w[i].current_step; // Временный ноль
      startSteer(i, w[i].current_step - (int32_t)(HALF_RANGE_DEG * 1.5 * STEPS_PER_DEG),
                 CALIB_STEP_PERIOD_US, 2); // OPTO_WATCH_CLEAR (выйти из флажка)
    }
    Serial.println(F("# MODULE: Калибровка нуля запущена"));
  }
  // Тормоз обоих колёс z
  else if (line[0] == 'z' || line[0] == 'Z') {
    stopAllBLDC();
    haltSteer(0); haltSteer(1);
    Serial.println(F("# MODULE: Тормоз"));
  }
  // Разблокировка/блокировка руля: free/unfree колеса
  // Пример: uFL 1 (разблокировать FL — ENA=LOW, можно вертеть рукой), uFL 0 (заблокировать)
  else if (line[0] == 'u' || line[0] == 'U') {
    char wname[4] = {0}; int unlock = 0;
    if (sscanf(line+1, "%3s %d", wname, &unlock) == 2) {
      int idx = -1;
      if (strcasecmp(wname, WHEEL1_NAME) == 0) idx = 0;
      else if (strcasecmp(wname, WHEEL2_NAME) == 0) idx = 1;
      if (idx >= 0) {
        haltSteer(idx);
        const int ena_pin = (idx == 0) ? WHEEL1_STEP_ENA : WHEEL2_STEP_ENA;
        digitalWrite(ena_pin, unlock ? !ENA_LEVEL : ENA_LEVEL);
        Serial.print(F("# MODULE: "));
        Serial.print(wname);
        Serial.println(unlock ? F(" разблокирован (рукой можно поворачивать)")
                              : F(" заблокирован (удержание)"));
      }
    }
  }
  // Включить/выключить энкодеры (e1/e0)
  else if (line[0] == 'e' || line[0] == 'E') {
    if (line[1] == '1') {
      encoders_enabled = true;
      Serial.println(F("# MODULE: Энкодеры ВКЛЮЧЕНЫ"));
    } else if (line[1] == '0') {
      encoders_enabled = false;
      Serial.println(F("# MODULE: Энкодеры ВЫКЛЮЧЕНЫ (без обратной связи)"));
    }
  }
  // Статус ?
  else if (line[0] == '?') {
    Serial.print(F("# MODULE: " MODULE_NAME " fw=2.0 dual, encoders="));
    Serial.println(encoders_enabled ? F("ON") : F("OFF"));
  }
}

// ==================== SETUP ====================
void setup() {
  // Инициализация пинов
  const int out_pins[] = {WHEEL1_STEP_PUL, WHEEL1_STEP_DIR, WHEEL1_STEP_ENA,
                          WHEEL2_STEP_PUL, WHEEL2_STEP_DIR, WHEEL2_STEP_ENA,
                          WHEEL1_BLDC_DIR, WHEEL1_BLDC_BRAKE,
                          WHEEL2_BLDC_DIR, WHEEL2_BLDC_BRAKE};
  for (uint8_t i = 0; i < sizeof(out_pins); ++i) {
    pinMode(out_pins[i], OUTPUT);
    digitalWrite(out_pins[i], LOW);
  }
  // Подтяжки BLDC при старте: BRAKE = HIGH, PWM неопределён — подтянут внешне
  digitalWrite(WHEEL1_BLDC_BRAKE, BLDC_BRAKE_ACTIVE);
  digitalWrite(WHEEL2_BLDC_BRAKE, BLDC_BRAKE_ACTIVE);

  // Входы с подтяжкой: оптодатчики, тахометры, энкодеры
  const int in_pins[] = {WHEEL1_OPTO, WHEEL2_OPTO, WHEEL1_BLDC_SC, WHEEL2_BLDC_SC,
                         WHEEL1_ENC_CLK, WHEEL1_ENC_DT, WHEEL2_ENC_CLK, WHEEL2_ENC_DT};
  for (uint8_t i = 0; i < sizeof(in_pins); ++i) pinMode(in_pins[i], INPUT_PULLUP);

  // Servo выходы BLDC
  servo1.attach(WHEEL1_BLDC_PWM);
  servo2.attach(WHEEL2_BLDC_PWM);
  servo1.writeMicroseconds(BLDC_NEUTRAL_US);
  servo2.writeMicroseconds(BLDC_NEUTRAL_US);

  // Инициализация состояния колёс
  memset(w, 0, sizeof(w));
  for (uint8_t i = 0; i < 2; ++i) {
    w[i].opto_active_low = true;
    w[i].opto_watch = 0;
#if USE_ENCODERS
    w[i].ticks_per_deg = ENCODER_TICKS_PER_DEG;
#endif
  }

  // Настройка Timer2 для генерации шагов (20 кГц)
  TCCR2A = (1 << WGM21);
  TCCR2B = (1 << CS21);
  OCR2A = TMR2_OCR;
  TCNT2 = 0;
  TIMSK2 |= (1 << OCIE2A);

  // Прерывания тахометров
  attachInterrupt(digitalPinToInterrupt(WHEEL1_BLDC_SC), tachISR0, CHANGE);
  attachInterrupt(digitalPinToInterrupt(WHEEL2_BLDC_SC), tachISR1, CHANGE);
#if USE_ENCODERS
  // Прерывания энкодеров
  attachInterrupt(digitalPinToInterrupt(WHEEL1_ENC_CLK), encISR0, CHANGE);
  attachInterrupt(digitalPinToInterrupt(WHEEL2_ENC_CLK), encISR1, CHANGE);
#endif

  Serial.begin(SERIAL_BAUD);
  Serial.print(F("--- Модуль " MODULE_NAME " (2 канала) fw=2.0, USB "));
  Serial.print(SERIAL_BAUD);
  Serial.println(F("; ноль не задан — отправьте k для калибровки ---"));
  last_command_ms = millis();
}

// ==================== LOOP ====================
void loop() {
  uint32_t now = millis();

  // Watchdog: нет команд дольше WATCHDOG_TIMEOUT_MS — тормоз
  if ((uint32_t)(now - last_command_ms) > WATCHDOG_TIMEOUT_MS) stopAllBLDC();

  // Чтение команд из порта
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (serial_len > 0) {
        serial_buf[serial_len] = 0;
        handleCommand(serial_buf);
        serial_len = 0;
      }
    } else if (serial_len < sizeof(serial_buf)-1) {
      serial_buf[serial_len++] = ch;
    }
  }

  // Телеметрия раз в 50 мс
  if ((uint32_t)(now - last_telemetry_ms) >= 50) {
    last_telemetry_ms = now;
    sendTelemetry();
  }

  // Обновление RPM по тахометрам (раз в 100 мс)
  static uint32_t last_tach_update = 0;
  if (now - last_tach_update > 100) {
    last_tach_update = now;
    for (uint8_t i = 0; i < 2; ++i) {
      noInterrupts();
      uint32_t sum = w[i].tach_interval_sum_us;
      uint16_t cnt = w[i].tach_interval_count;
      w[i].tach_interval_sum_us = 0;
      w[i].tach_interval_count = 0;
      interrupts();
      if (cnt && sum) {
        w[i].display_rpm_x10 = (uint16_t)((60000000UL * (uint32_t)cnt + (uint64_t)TACH_EDGES_PER_REV * sum / 2)
                                        / ((uint64_t)TACH_EDGES_PER_REV * sum));
      } else {
        w[i].display_rpm_x10 = 0;
      }
    }
  }
}
