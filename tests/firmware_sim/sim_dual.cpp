// Хост-симуляция двухканального моторного модуля Zapret fw30
// (firmware/motor_dual_module): одна плата = два колеса, один USB.
//
// Сборка и запуск (это делает tests/test_dual_firmware.py):
//   g++ -std=c++17 -I tests/firmware_sim/stubs tests/firmware_sim/sim_dual.cpp -o sim_dual
//   ./sim_dual check      — проверки самой прошивки (роль, имена колёс, e1/em, кадры)
//   ./sim_dual tlm        — вывести @TLM/@F обеих плат для разбора сервером
//   ./sim_dual pty /tmp/dual — две платы за псевдотерминалами /tmp/dual-FRONT и /tmp/dual-REAR
//
// В одном процессе живут ОБА типа плат: тип задаётся до включения скетча
// (MODULE_TYPE), а сам скетч больше не переопределяет его сам (см. #ifndef
// MODULE_TYPE в прошивке) — иначе два включения дали бы одинаковые имена.
#include "arduino_sim.h"

#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <sstream>
#include <termios.h>
#include <thread>
#include <utility>
#include <unistd.h>

sim::Board board_front, board_rear;

namespace dual_front {
#define SIM_BOARD board_front
#define MODULE_TYPE FRONT
#include "board_prelude.h"
#include "../../firmware/motor_dual_module/motor_dual_module.ino"
#undef SIM_BOARD
}  // namespace dual_front
#undef MODULE_TYPE
#undef WHEEL1_NAME
#undef WHEEL2_NAME
#undef WHEEL1_INVERT_DIR
#undef WHEEL2_INVERT_DIR

namespace dual_rear {
#define SIM_BOARD board_rear
#define MODULE_TYPE REAR
#include "board_prelude.h"
#include "../../firmware/motor_dual_module/motor_dual_module.ino"
#undef SIM_BOARD
}  // namespace dual_rear
#undef MODULE_TYPE
#undef WHEEL1_NAME
#undef WHEEL2_NAME

static int failures = 0;

#define CHECK(cond, ...)                                                   \
  do {                                                                     \
    if (!(cond)) {                                                         \
      ++failures;                                                          \
      std::fprintf(stderr, "  FAIL %s:%d: %s — ", __FILE__, __LINE__, #cond); \
      std::fprintf(stderr, __VA_ARGS__);                                   \
      std::fprintf(stderr, "\n");                                          \
    }                                                                      \
  } while (0)

static std::vector<sim::Board*> all_boards() { return {&board_front, &board_rear}; }

static void bind_boards() {
  board_front.name = "FRONT";
  board_front.setup_fn = dual_front::setup;
  board_front.loop_fn = dual_front::loop;
  board_front.isr_fn = dual_front::TIMER2_COMPA_vect_handler;
  board_rear.name = "REAR";
  board_rear.setup_fn = dual_rear::setup;
  board_rear.loop_fn = dual_rear::loop;
  board_rear.isr_fn = dual_rear::TIMER2_COMPA_vect_handler;
}

static void boot_all() {
  sim::boards = all_boards();
  for (auto it = sim::boards.rbegin(); it != sim::boards.rend(); ++it) {
    (*it)->setup_fn();
  }
  sim::run_for_ms(5);
}

static std::string packet(const std::string& first, const std::string& second,
                          const std::string& common) {
  std::string body = "@C " + first + "|" + second + "|" + common;
  char suffix[8];
  std::snprintf(suffix, sizeof(suffix), " %04X", dual_front::crc16(body.c_str(), body.size()));
  return body + suffix;
}

static void send_command(sim::Board& board, const std::string& command) {
  std::istringstream in(command);
  std::string head, target;
  in >> head >> target;
  const bool first = target == (board.name == std::string("FRONT") ? "FL" : "RL");
  const bool second = target == (board.name == std::string("FRONT") ? "FR" : "RR");
  board.serial.send(packet(first ? command : "-", second ? command : "-",
                           first || second ? "-" : command));
}

static bool has(const sim::Board& board, const char* text) {
  return board.serial.output.find(text) != std::string::npos;
}

// Последняя строка с данным префиксом (без \r) — из живого вывода платы.
static std::string last_line(const sim::Board& board, const char* prefix) {
  const size_t at = board.serial.output.rfind(prefix);
  if (at == std::string::npos) return std::string();
  const size_t end = board.serial.output.find('\n', at);
  std::string line = board.serial.output.substr(
      at, end == std::string::npos ? std::string::npos : end - at);
  while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) line.pop_back();
  return line;
}

// ------------------------------------------------------------------ проверки
// Тот же контракт, что держит сервер: @F = 21 поле после «@F» (fw≥26),
// @TLM = именованные ключи, CRC16/Modbus в конце каждой строки.
static void check_fast_frame(const sim::Board& board, const char* role) {
  const std::string line = last_line(board, "@F ");
  CHECK(!line.empty(), "%s: кадра @F нет", role);
  if (line.empty()) return;
  std::istringstream input(line);
  std::string token;
  int fields = 0;
  while (input >> token) ++fields;
  CHECK(fields == 22, "%s: в @F %d токенов (@F + 20 значений + crc), ожидалось 22: %s",
        role, fields, line.c_str());
}

static int last_fast_status(const sim::Board& board, int wanted_role) {
  std::istringstream input(board.serial.output);
  std::string line;
  int found = -1;
  while (std::getline(input, line)) {
    if (line.rfind("@F ", 0) != 0) continue;
    std::istringstream frame(line);
    std::string tag;
    int firmware = 0, role = 0, deg = 0, target = 0, status = -1;
    frame >> tag >> firmware >> role >> deg >> target >> status;
    if (frame && role == wanted_role) found = status;
  }
  return found;
}

static void check_full_frame(const sim::Board& board, const char* role, const char* wheel) {
  const std::string prefix = std::string("@TLM mod=") + wheel;
  const std::string line = last_line(board, prefix.c_str());
  CHECK(!line.empty(), "%s: кадра @TLM mod=%s нет", role, wheel);
  if (line.empty()) return;
  for (const char* key : {"mod=", "deg=", "tgt=", "fw=", "enc=", "em=", "eh=", "dmax=", "crc="}) {
    CHECK(line.find(key) != std::string::npos, "%s: в @TLM mod=%s нет ключа %s: %s",
          role, wheel, key, line.c_str());
  }
}

static int run_check() {
  bind_boards();
  boot_all();

  // 1. Роль и имена колёс: у ЗАДНЕГО модуля обязаны быть RL/RR, иначе обе
  //    платы заявят FL и сервер ловит «Два порта сообщают FL».
  CHECK(has(board_front, "--- MODULE FRONT (FL+FR) fw35"),
        "приветствие переднего модуля: %s", board_front.serial.output.c_str());
  CHECK(has(board_rear, "--- MODULE REAR (RL+RR) fw35"),
        "приветствие заднего модуля: %s", board_rear.serial.output.c_str());
  CHECK(std::strcmp(dual_front::w[0].name, "FL") == 0 &&
        std::strcmp(dual_front::w[1].name, "FR") == 0,
        "FRONT CH1/CH2 должны быть FL/FR");
  CHECK(std::strcmp(dual_rear::w[0].name, "RL") == 0 &&
        std::strcmp(dual_rear::w[1].name, "RR") == 0,
        "REAR CH1/CH2 должны быть RL/RR");
  // Направление тяги зеркалится по физической стороне колеса, не номеру канала.
  dual_front::set_drive(dual_front::w[0], 5);  // CH1=FL, левое
  dual_front::set_drive(dual_front::w[1], 5);  // CH2=FR, правое
  dual_rear::set_drive(dual_rear::w[0], 5);    // CH1=RL, левое
  dual_rear::set_drive(dual_rear::w[1], 5);    // CH2=RR, правое
  CHECK(board_front.level[4] == HIGH && board_front.level[23] == LOW &&
        board_rear.level[4] == HIGH && board_rear.level[23] == LOW,
        "DIR тяги должен инвертироваться для физических правых колёс FR/RR");
  dual_front::set_drive(dual_front::w[0], 0); dual_front::set_drive(dual_front::w[1], 0);
  dual_rear::set_drive(dual_rear::w[0], 0); dual_rear::set_drive(dual_rear::w[1], 0);

  // 2. «em 1» без подключённых энкодеров прошивка должна была отклонять —
  //    именно это ломало связь, пока сервер не слал e1 при открытии порта.
  send_command(board_front, "em 1");
  sim::run_for_ms(5);
  CHECK(has(board_front, "Сначала e1"), "em 1 без e1 должен отклоняться: %s",
        last_line(board_front, "# ").c_str());

  // 3. Обе формы включения энкодеров: слитная «e1» (так пишут docs и шлёт
  //    сервер) и с пробелом «e 1» (так проверяет сама прошивка).
  send_command(board_front, "e1");
  sim::run_for_ms(5);
  CHECK(has(board_front, "энкодеры ON"), "e1 не подключил энкодеры: %s",
        board_front.serial.output.c_str());
  send_command(board_rear, "e 1");
  sim::run_for_ms(5);
  CHECK(has(board_rear, "энкодеры ON"), "e 1 не подключил энкодеры: %s",
        board_rear.serial.output.c_str());

  send_command(board_front, "em 1");
  send_command(board_rear, "em 1");
  sim::run_for_ms(10);
  CHECK(has(board_front, "доводка ON"), "em 1 после e1 не принял передний: %s",
        board_front.serial.output.c_str());
  CHECK(has(board_rear, "доводка ON"), "em 1 после e 1 не принял задний: %s",
        board_rear.serial.output.c_str());

  // 4. Кадры обеих плат: по два колеса на порт, свои имена и свои ключи.
  //    Первый @TLM выходит через 200 мс после сбоя/сброса таймера.
  sim::run_for_ms(300);
  check_full_frame(board_front, "FRONT", "FL");
  check_full_frame(board_front, "FRONT", "FR");
  check_full_frame(board_rear, "REAR", "RL");
  check_full_frame(board_rear, "REAR", "RR");
  CHECK(last_line(board_front, "@TLM mod=FL").find("em=1") != std::string::npos,
        "после em 1 кадр FL должен нести em=1: %s",
        last_line(board_front, "@TLM mod=FL").c_str());
  check_fast_frame(board_front, "FRONT");
  check_fast_frame(board_rear, "REAR");

  // Sensor channels must remain independent on both wheels per module:
  // left opto is D18, right opto is D25; both active-low inputs must survive
  // telemetry formatting for each role, not only the right-hand channels.
  for (sim::Board* board : all_boards()) {
    board->input_override_enabled[18] = true;
    board->input_override_level[18] = LOW;
    board->input_override_enabled[25] = true;
    board->input_override_level[25] = LOW;
  }
  dual_front::send_tlm(dual_front::w[0]);
  dual_front::send_tlm(dual_front::w[1]);
  dual_rear::send_tlm(dual_rear::w[0]);
  dual_rear::send_tlm(dual_rear::w[1]);
  for (const auto& wheel : {std::pair<const sim::Board*, const char*>{&board_front, "FL"},
                            {&board_front, "FR"}, {&board_rear, "RL"}, {&board_rear, "RR"}}) {
    const std::string line = last_line(*wheel.first, (std::string("@TLM mod=") + wheel.second).c_str());
    CHECK(line.find("opto=1") != std::string::npos,
          "%s: LOW на его входе оптодатчика потерян в телеметрии: %s", wheel.second, line.c_str());
  }
  dual_front::send_fast_tlm(dual_front::w[0]);
  dual_front::send_fast_tlm(dual_front::w[1]);
  dual_rear::send_fast_tlm(dual_rear::w[0]);
  dual_rear::send_fast_tlm(dual_rear::w[1]);
  for (const auto& role : {std::pair<const sim::Board*, int>{&board_front, 1},
                           {&board_front, 2}, {&board_rear, 3}, {&board_rear, 4}}) {
    const int status = last_fast_status(*role.first, role.second);
    CHECK(status >= 0 && (status & 0x08),
          "роль %d: active-low оптодатчик не отмечен битом 0x08 в @F (status=%d)",
          role.second, status);
  }

  // Each active-low input must report independently, including when the
  // neighbour on the same USB board is inactive.
  for (int pin : {18, 25}) {
    for (sim::Board* board : all_boards()) {
      board->input_override_level[18] = pin == 18 ? LOW : HIGH;
      board->input_override_level[25] = pin == 25 ? LOW : HIGH;
    }
    dual_front::send_fast_tlm(dual_front::w[0]); dual_front::send_fast_tlm(dual_front::w[1]);
    dual_rear::send_fast_tlm(dual_rear::w[0]); dual_rear::send_fast_tlm(dual_rear::w[1]);
    for (const auto& role : {std::pair<const sim::Board*, int>{&board_front, 1},
                             {&board_front, 2}, {&board_rear, 3}, {&board_rear, 4}}) {
      const int status = last_fast_status(*role.first, role.second);
      CHECK(status >= 0 && bool(status & 0x08) == ((role.second % 2 == 1) == (pin == 18)),
            "роль %d: перепутан/потерян независимый оптодатчик (pin=%d status=%d)",
            role.second, pin, status);
    }
  }

  // Both commands are validated before either is applied.
  board_front.serial.send(packet("w FL 10", "w FR 20", "-"));
  sim::run_for_ms(5);
  CHECK(dual_front::w[0].target_step == dual_front::deg_to_steps(10) &&
        dual_front::w[1].target_step == dual_front::deg_to_steps(20),
        "пакет не применил независимые команды FL и FR");
  int32_t first_before = dual_front::w[0].target_step;
  int32_t second_before = dual_front::w[1].target_step;
  std::string broken = packet("w FL 30", "-", "-");
  broken.back() = broken.back() == '0' ? '1' : '0';
  board_front.serial.send(broken);
  board_front.serial.send(packet("w FL 30", "w RR 40", "-"));
  board_front.serial.send(packet("w FL 30", "t FR broken", "-"));
  board_front.serial.send("w FL 50");  // non-STOP legacy command is rejected
  sim::run_for_ms(5);
  CHECK(dual_front::w[0].target_step == first_before && dual_front::w[1].target_step == second_before,
        "исполнен битый пакет, чужая роль или незащищённая команда");
  // Every single-bit corruption and every truncation must be rejected before
  // either channel is changed (including damage to the address and checksum).
  const std::string original = packet("w FL 30", "w FR 40", "-");
  for (size_t i = 0; i < original.size(); ++i) {
    board_front.serial.send(original.substr(0, i));
    sim::run_for_ms(1);
    for (int bit = 0; bit < 8; ++bit) {
      std::string corrupted = original;
      corrupted[i] ^= (1 << bit);
      board_front.serial.send(corrupted);
      sim::run_for_ms(1);
      CHECK(dual_front::w[0].target_step == first_before && dual_front::w[1].target_step == second_before,
            "повреждённый пакет применился: байт %zu бит %d", i, bit);
    }
  }
  board_front.serial.send(packet("-", "w FR 40", "-"));
  sim::run_for_ms(5);
  CHECK(dual_front::w[0].target_step == first_before &&
        dual_front::w[1].target_step == dual_front::deg_to_steps(40),
        "пустой слот изменил соседнее колесо или команда FR не прошла");
  board_front.serial.send("b");  // emergency STOP still works without CRC
  sim::run_for_ms(5);
  CHECK(!dual_front::w[0].is_moving && !dual_front::w[1].is_moving,
        "незащищённый аварийный STOP не сработал");

  // Unknown board's wheel must not be treated as a local broadcast.
  dual_front::w[0].target_step = 123; dual_front::w[1].target_step = 456;
  send_command(board_front, "w RL 25");
  sim::run_for_ms(5);
  CHECK(dual_front::w[0].target_step == 123 && dual_front::w[1].target_step == 456,
        "адрес чужой платы изменил местные колёса");
  // An overlong line may not execute its valid-looking prefix.
  send_command(board_front, std::string("w FL 30 ") + std::string(220, 'x'));
  sim::run_for_ms(5);
  CHECK(dual_front::w[0].target_step == 123 && dual_front::w[1].target_step == 456,
        "переполненная строка выполнилась как усечённая команда");
  dual_front::w[0].target_step = 0; dual_front::w[1].target_step = 0;

  // Each addressed lock changes only its own ENA output, on both boards.
  for (const auto& board : {std::pair<sim::Board*, const char*>{&board_front, "FL"},
                            {&board_front, "FR"}, {&board_rear, "RL"}, {&board_rear, "RR"}}) {
    int pin = (std::strcmp(board.second, "FL") == 0 || std::strcmp(board.second, "RL") == 0) ? 8 : 11;
    send_command(*board.first, std::string("u ") + board.second + " 1");
    sim::run_for_ms(5);
    CHECK(board.first->level[pin] == LOW, "%s: unlock не дошёл", board.second);
    send_command(*board.first, std::string("u ") + board.second + " 0");
    sim::run_for_ms(5);
    CHECK(board.first->level[pin] == HIGH, "%s: lock не дошёл", board.second);
  }

  // The wire v value is Servo.write (0..150), not a percent; f/b sets
  // logical direction independently and right wheels invert their DIR pin.
  for (const auto& spec : {std::pair<sim::Board*, const char*>{&board_front, "FL"},
                            {&board_front, "FR"}, {&board_rear, "RL"}, {&board_rear, "RR"}}) {
    bool right = !std::strcmp(spec.second, "FR") || !std::strcmp(spec.second, "RR");
    int pwm = right ? 12 : 3, dir = right ? 23 : 4;
    for (int value : {1, 40, 75, 150}) {
      for (const char* direction : {"f", "b"}) {
        send_command(*spec.first, std::string("v ") + spec.second + " " + std::to_string(value) + " " + direction);
        sim::run_for_ms(5);
        CHECK(spec.first->servo_values_by_pin[pwm] == value, "%s v %d: неверное значение Servo", spec.second, value);
        CHECK(spec.first->level[dir] == (((direction[0] == 'f') != right) ? HIGH : LOW),
              "%s v %d %s: неверное направление", spec.second, value, direction);
      }
    }
    send_command(*spec.first, std::string("v ") + spec.second + " 151 b");
    sim::run_for_ms(700);
    CHECK(spec.first->level[right ? 24 : 5] == HIGH, "%s: watchdog не остановил после некорректной v", spec.second);
  }
  send_command(board_front, "v FL 10 b");
  sim::run_for_ms(700);
  CHECK(dual_front::w[0].drive_percent == 0 && board_front.level[5] == HIGH,
        "watchdog не остановил прямую тягу");

  // Heartbeat confirmation belongs to a wheel, not the shared USB board.
  dual_front::w[0].zero_step = dual_front::w[0].step;
  dual_front::w[0].target_step = dual_front::w[0].step;
  dual_front::w[0].calibrated = true;
  send_command(board_front, "b FL 123");
  send_command(board_front, "j FL 123 7 10 0");
  sim::run_for_ms(5);
  CHECK(dual_front::w[0].live_id == 123 && dual_front::w[0].live_seq == 7 &&
        dual_front::w[1].live_id == 0 && dual_front::w[1].live_seq == 0,
        "ACK FL ошибочно подтверждает heartbeat соседнего FR");
  dual_front::send_tlm(dual_front::w[0]); dual_front::send_tlm(dual_front::w[1]);
  CHECK(last_line(board_front, "@TLM mod=FL").find("live_id=123 live_seq=7") != std::string::npos &&
        last_line(board_front, "@TLM mod=FR").find("live_id=0 live_seq=0") != std::string::npos,
        "полная телеметрия содержит общий ACK вместо независимых ACK колёс");
  uint32_t heartbeat_time = dual_front::w[0].last_drive_ms;
  send_command(board_front, "j FL 123 7 10 0");  // repeated sequence
  sim::run_for_ms(5);
  CHECK(dual_front::w[0].live_seq == 7 && dual_front::w[0].last_drive_ms == heartbeat_time,
        "повтор heartbeat изменил seq или продлил watchdog");
  send_command(board_front, "b FL 456");
  send_command(board_front, "j FL 123 8 10 0");
  sim::run_for_ms(5);
  CHECK(dual_front::w[0].drive_percent == 0 && dual_front::w[0].live_id == 0,
        "задержавшийся heartbeat снова включил тягу после STOP");

  // Manual zero is not an optical zero; an exhausted sensor search reports
  // a real error rather than hanging forever or claiming calibration.
  dual_front::set_zero_here(dual_front::w[0]);
  dual_front::send_tlm(dual_front::w[0]);
  CHECK(last_line(board_front, "@TLM mod=FL").find("home=manual") != std::string::npos,
        "ручной ноль выдан за ноль по оптодатчику");
  dual_front::w[0].calib_running = true;
  dual_front::w[0].is_moving = false;
  dual_front::w[0].opto_event = false;
  dual_front::calibrate_tick(dual_front::w[0]);
  dual_front::send_fast_tlm(dual_front::w[0]);
  CHECK(!dual_front::w[0].calib_running && !dual_front::w[0].calibrated &&
        ((last_fast_status(board_front, 1) >> 8) & 0x0F) == 1,
        "ошибка поиска оптодатчика не попала в телеметрию");

  // USB TX can be blocked indefinitely: telemetry must not block the loop or
  // postpone STOP. Overflow must drop whole lines rather than corrupt frames.
  board_front.serial.writable = 0;
  for (int i = 0; i < 30; ++i) dual_front::send_fast_tlm(dual_front::w[i % 2]);
  send_command(board_front, "v FL 60 f");
  sim::run_for_ms(5);
  CHECK(dual_front::w[0].drive_percent != 0, "полный TX заблокировал приём команды");
  send_command(board_front, "b FL 888");
  sim::run_for_ms(5);
  CHECK(dual_front::w[0].drive_percent == 0 && dual_front::w[0].brake_id == 888,
        "полный TX заблокировал STOP");
  board_front.serial.writable = 63;
  sim::run_for_ms(5);

  // 5. Адресная команда: @Z отвечает ролью колеса (FL=1 … RR=4) и CRC.
  send_command(board_rear, "zq RR 4242");
  sim::run_for_ms(5);
  const std::string zack = last_line(board_rear, "@Z ");
  CHECK(zack.rfind("@Z 35 4 4242 6 ", 0) == 0, "zq RR должен ответить ролью 4: %s",
        zack.c_str());
  CHECK(zack.size() > 5, "в @Z нет CRC: %s", zack.c_str());
  CHECK(!dual_rear::w[1].calib_running, "неподдерживаемый zq не должен запускать калибровку");

  // 6. Адресное руление не задевает соседнее колесо того же модуля.
  send_command(board_front, "w FL 12.5");
  sim::run_for_ms(400);
  CHECK(last_line(board_front, "@TLM mod=FL").find("tgt=12.5") != std::string::npos,
        "w FL не задал цель FL: %s", last_line(board_front, "@TLM mod=FL").c_str());
  CHECK(last_line(board_front, "@TLM mod=FR").find("tgt=0.0") != std::string::npos
        && last_line(board_front, "@TLM mod=FR").find("tgt=12.5") == std::string::npos,
        "w FL задел и FR: %s", last_line(board_front, "@TLM mod=FR").c_str());

  if (failures) std::fprintf(stderr, "проверок не прошло: %d\n", failures);
  return failures ? 1 : 0;
}

// --------------------------------------------------- дамп кадров для сервера
static int run_tlm() {
  bind_boards();
  boot_all();
  // Включаем энкодеры так же, как это делает сервер при открытии порта.
  for (sim::Board* board : all_boards()) send_command(*board, "e1");
  sim::run_for_ms(5);
  for (sim::Board* board : all_boards()) send_command(*board, "em 1");
  sim::run_for_ms(700);
  for (sim::Board* board : all_boards()) {
    std::istringstream input(board->serial.output);
    std::string line;
    while (std::getline(input, line)) {
      while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) line.pop_back();
      if (line.rfind("@TLM ", 0) == 0 || line.rfind("@F ", 0) == 0)
        std::printf("%s\n", line.c_str());
    }
  }
  return 0;
}

// ------------------------------------------------------- две платы за PTY
static int run_pty(const char* link_base) {
  bind_boards();
  struct Link {
    int fd;
    std::string path;
    size_t sent = 0;
  };
  std::vector<Link> links;
  const auto boards = all_boards();
  for (sim::Board* board : boards) {
    const int fd = posix_openpt(O_RDWR | O_NOCTTY);
    if (fd < 0 || grantpt(fd) != 0 || unlockpt(fd) != 0) {
      std::perror("posix_openpt");
      return 2;
    }
    const int slave = open(ptsname(fd), O_RDWR | O_NOCTTY);
    if (slave >= 0) {
      termios mode;
      if (tcgetattr(slave, &mode) == 0) {
        cfmakeraw(&mode);
        tcsetattr(slave, TCSANOW, &mode);
      }
      close(slave);
    }
    Link link;
    link.fd = fd;
    link.path = std::string(link_base) + "-" + board->name;
    unlink(link.path.c_str());
    if (symlink(ptsname(fd), link.path.c_str()) != 0) {
      std::perror("symlink");
      return 2;
    }
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
    links.push_back(link);
  }
  boot_all();
  std::printf("модули: %s-FRONT и %s-REAR → псевдотерминалы\n", link_base, link_base);
  std::fflush(stdout);
  const auto wall_start = std::chrono::steady_clock::now();
  const int64_t sim_start = sim::now_us;
  for (;;) {
    const auto current = all_boards();
    for (size_t i = 0; i < links.size(); ++i) {
      char buffer[256];
      const ssize_t got = read(links[i].fd, buffer, sizeof(buffer));
      for (ssize_t j = 0; j < got; ++j) current[i]->serial.input.push_back((uint8_t)buffer[j]);
    }
    sim::run_for_ms(10);
    for (size_t i = 0; i < links.size(); ++i) {
      const std::string& out = current[i]->serial.output;
      if (out.size() > links[i].sent) {
        const ssize_t written = write(links[i].fd, out.data() + links[i].sent,
                                      out.size() - links[i].sent);
        if (written > 0) links[i].sent += (size_t)written;
      }
    }
    std::this_thread::sleep_until(wall_start + std::chrono::microseconds(sim::now_us - sim_start));
  }
}

int main(int argc, char** argv) {
  if (argc > 2 && std::strcmp(argv[1], "pty") == 0) return run_pty(argv[2]);
  if (argc > 1 && std::strcmp(argv[1], "tlm") == 0) return run_tlm();
  if (argc > 1 && std::strcmp(argv[1], "check") == 0) return run_check();
  return run_check();
}
