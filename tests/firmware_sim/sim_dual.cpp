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
  CHECK(has(board_front, "--- MODULE FRONT (FL+FR) fw33"),
        "приветствие переднего модуля: %s", board_front.serial.output.c_str());
  CHECK(has(board_rear, "--- MODULE REAR (RL+RR) fw33"),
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
  board_front.serial.send("em 1");
  sim::run_for_ms(5);
  CHECK(has(board_front, "Сначала e1"), "em 1 без e1 должен отклоняться: %s",
        last_line(board_front, "# ").c_str());

  // 3. Обе формы включения энкодеров: слитная «e1» (так пишут docs и шлёт
  //    сервер) и с пробелом «e 1» (так проверяет сама прошивка).
  board_front.serial.send("e1");
  sim::run_for_ms(5);
  CHECK(has(board_front, "энкодеры ON"), "e1 не подключил энкодеры: %s",
        board_front.serial.output.c_str());
  board_rear.serial.send("e 1");
  sim::run_for_ms(5);
  CHECK(has(board_rear, "энкодеры ON"), "e 1 не подключил энкодеры: %s",
        board_rear.serial.output.c_str());

  board_front.serial.send("em 1");
  board_rear.serial.send("em 1");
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

  // 5. Адресная команда: @Z отвечает ролью колеса (FL=1 … RR=4) и CRC.
  board_rear.serial.send("zq RR 4242");
  sim::run_for_ms(5);
  const std::string zack = last_line(board_rear, "@Z ");
  CHECK(zack.rfind("@Z 33 4 4242 1 ", 0) == 0, "zq RR должен ответить ролью 4: %s",
        zack.c_str());
  CHECK(zack.size() > 5, "в @Z нет CRC: %s", zack.c_str());

  // 6. Адресное руление не задевает соседнее колесо того же модуля.
  board_front.serial.send("w FL 12.5");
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
  for (sim::Board* board : all_boards()) board->serial.send("e1");
  sim::run_for_ms(5);
  for (sim::Board* board : all_boards()) board->serial.send("em 1");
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
