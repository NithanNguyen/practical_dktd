// test_fsm.cpp - kiem thu loi FSM (firmware/src/sort_fsm.h) tren PC, khong can ESP32.
//   g++ -std=c++17 -Wall -Wextra -I../firmware/src test_fsm.cpp -o test_fsm && ./test_fsm
// Moi kich ban kiem tra trang thai dich, hanh dong va ma phep chuyen; cuoi cung bao phu T1..T18.
#include <cstdio>
#include <cstdlib>
#include <set>
#include <string>
#include "sort_fsm.h"

using namespace lab5;

static std::set<int> g_cov;
static int g_fail = 0, g_checks = 0;

#define CHECK(cond)                                                              \
  do {                                                                           \
    g_checks++;                                                                  \
    if (!(cond)) {                                                               \
      g_fail++;                                                                  \
      std::printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);             \
    }                                                                            \
  } while (0)

struct Rig {
  SortFsm f;
  uint32_t now = 0;
  Inputs base;
  bool verbose;
  explicit Rig(bool sensor = true, bool model = true, bool autoBoot = false, bool v = true) : verbose(v) {
    base.sensorOk = sensor;
    base.hasModel = model;
    base.autoBoot = autoBoot;
  }
  Actions step(Inputs in) {
    in.now = now;
    State from = f.state();
    Actions a = f.step(in);
    if (a.transition) {
      g_cov.insert(a.transition);
      if (verbose)
        std::printf("  t=%6u ms  T%-2u %-12s -> %-12s%s%s\n", now, a.transition, stateName(from), stateName(f.state()),
                    a.msg ? "  # " : "", a.msg ? a.msg : "");
    }
    now += 10;
    return a;
  }
  Actions tick() { return step(base); }
  Actions cmd(bool Inputs::*flag) { Inputs in = base; in.cmdAny = true; in.*flag = true; return step(in); }
  Actions meas(Label l, float c, bool io = true) {
    Inputs in = base; in.hasMeas = true; in.meas = {io, l, c}; return step(in);
  }
  Actions done(bool ok) { Inputs in = base; in.armDone = true; in.armOk = ok; return step(in); }
  void toAutoWait() { tick(); cmd(&Inputs::cmdAutoOn); }
};

static void title(const char* s) { std::printf("\n[%s]\n", s); }

int main() {
  title("1. Khoi dong thuong, AUTO 1, nap DO on dinh 3 lan -> ngan DO");
  {
    Rig r;
    Actions a = r.tick();
    CHECK(r.f.state() == State::MANUAL && a.armHome && a.outputOn);
    a = r.cmd(&Inputs::cmdAutoOn);
    CHECK(r.f.state() == State::AUTO_WAIT && a.armHome);
    r.now += 600;
    a = r.tick();
    CHECK(a.measure);
    a = r.meas(Label::NO_CAP, 243);
    CHECK(r.f.state() == State::AUTO_WAIT);
    a = r.meas(Label::RED, 424);
    CHECK(r.f.state() == State::AUTO_CONFIRM && a.measure);
    a = r.meas(Label::RED, 430);
    CHECK(r.f.state() == State::AUTO_CONFIRM && a.transition == 10);
    a = r.meas(Label::RED, 426);
    CHECK(r.f.state() == State::AUTO_SORT && a.armSort && a.bin == Bin::RED);
    a = r.done(true);
    CHECK(r.f.state() == State::AUTO_WAIT && r.f.count(Bin::RED) == 1);
  }

  title("2. C dao dong > 3 % (dang dat nap) -> dem lai; nhac nap -> ve AUTO_WAIT");
  {
    Rig r;
    r.toAutoWait();
    r.meas(Label::WHITE, 356);
    Actions a = r.meas(Label::WHITE, 400);   // lech 12 % -> n = 1
    CHECK(r.f.state() == State::AUTO_CONFIRM && !a.armSort);
    r.meas(Label::WHITE, 402);
    a = r.meas(Label::NO_CAP, 243);
    CHECK(r.f.state() == State::AUTO_WAIT && a.transition == 9);
  }

  title("3. Mau la (UNKNOWN) on dinh -> vung vut bo, bao loi");
  {
    Rig r;
    r.toAutoWait();
    r.meas(Label::UNKNOWN, 500);
    r.meas(Label::UNKNOWN, 505);
    Actions a = r.meas(Label::UNKNOWN, 498);
    CHECK(a.armSort && a.bin == Bin::REJECT && a.msg && std::string(a.msg).find("UNKNOWN") != std::string::npos);
  }

  title("4. AUTO BOOT: het 5 s -> AUTO; co lenh -> huy; thieu model -> tu choi");
  {
    Rig r(true, true, true);
    r.tick();
    CHECK(r.f.state() == State::BOOT_WAIT);
    r.now += 4900;
    r.tick();
    CHECK(r.f.state() == State::BOOT_WAIT);
    r.now += 200;
    Actions a = r.tick();
    CHECK(r.f.state() == State::AUTO_WAIT && a.armHome);

    Rig r2(true, true, true);
    r2.tick();
    Inputs in = r2.base; in.cmdAny = true;
    r2.step(in);
    CHECK(r2.f.state() == State::MANUAL);

    Rig r3(true, false, true);
    r3.tick();
    r3.now += 5100;
    r3.tick();
    CHECK(r3.f.state() == State::MANUAL && !r3.f.autoReq());
    Actions b = r3.cmd(&Inputs::cmdAutoOn);
    CHECK(r3.f.state() == State::MANUAL && b.msg != nullptr);   // AUTO_REFUSED
  }

  title("5. AUTO 0 khi dang cho / khi dang gap (lam xong chu trinh roi moi dung)");
  {
    Rig r;
    r.toAutoWait();
    r.cmd(&Inputs::cmdAutoOff);
    CHECK(r.f.state() == State::MANUAL);
    r.cmd(&Inputs::cmdAutoOn);
    r.meas(Label::GREEN, 300); r.meas(Label::GREEN, 301); r.meas(Label::GREEN, 302);
    CHECK(r.f.state() == State::AUTO_SORT);
    r.cmd(&Inputs::cmdAutoOff);
    CHECK(r.f.state() == State::AUTO_SORT);
    r.done(true);
    CHECK(r.f.state() == State::MANUAL);
  }

  title("6. FAILSAFE SENSOR: 3 lan do vo ly lien tiep (loi I2C, C = 0)");
  {
    Rig r;
    r.toAutoWait();
    r.meas(Label::UNKNOWN, 0, false);
    r.meas(Label::UNKNOWN, 0, false);
    CHECK(r.f.state() != State::FAILSAFE);
    Actions a = r.meas(Label::UNKNOWN, 0, false);
    CHECK(r.f.state() == State::FAILSAFE && r.f.fault() == Fault::SENSOR && a.outputOn && !r.f.autoReq());
    Inputs in = r.base; in.sensorOk = false; in.cmdClear = true; in.cmdAny = true;
    r.step(in);
    CHECK(r.f.state() == State::FAILSAFE);                     // cam bien van loi -> khong cho xoa
    a = r.cmd(&Inputs::cmdClear);
    CHECK(r.f.state() == State::MANUAL && !r.f.autoReq());     // khong tu quay lai AUTO
  }

  title("7. FAILSAFE MOTION: loi IK / gioi han trong chu trinh, ke ca lenh tay");
  {
    Rig r;
    r.toAutoWait();
    r.meas(Label::RED, 424); r.meas(Label::RED, 425); r.meas(Label::RED, 426);
    Actions a = r.done(false);
    CHECK(r.f.state() == State::FAILSAFE && r.f.fault() == Fault::MOTION && a.holdPose && a.outputOn);
    a = r.cmd(&Inputs::cmdAutoOn);
    CHECK(r.f.state() == State::FAILSAFE);                     // AUTO bi chan trong FAILSAFE
    a = r.cmd(&Inputs::cmdClear);
    CHECK(r.f.state() == State::MANUAL && a.armHome);
    a = r.done(false);                                          // lenh ARM SORT tay that bai
    CHECK(r.f.state() == State::FAILSAFE);
  }

  title("8. FAILSAFE ESTOP: ARM OFF giua chu trinh -> ngung xung; CLEAR -> resync Home");
  {
    Rig r;
    r.toAutoWait();
    r.meas(Label::WHITE, 380); r.meas(Label::WHITE, 381); r.meas(Label::WHITE, 382);
    Actions a = r.cmd(&Inputs::cmdEstop);
    CHECK(r.f.state() == State::FAILSAFE && r.f.fault() == Fault::ESTOP && !a.outputOn);
    a = r.tick();
    CHECK(!a.outputOn);
    a = r.cmd(&Inputs::cmdClear);
    CHECK(r.f.state() == State::MANUAL && a.resyncHome && a.outputOn);
    // ARM OFF khi dang FAILSAFE MOTION -> nang len ESTOP, ngung xung
    Rig r2;
    r2.tick();
    r2.done(false);
    a = r2.cmd(&Inputs::cmdEstop);
    CHECK(r2.f.fault() == Fault::ESTOP && !a.outputOn);
  }

  title("9. FAILSAFE ABNORMAL_RESET: watchdog/sut ap reset voi AUTO BOOT = 1");
  {
    Rig r(true, true, true);
    Inputs in = r.base; in.abnormalReset = true;
    Actions a = r.step(in);
    CHECK(r.f.state() == State::FAILSAFE && r.f.fault() == Fault::ABNORMAL_RESET && !a.outputOn && !a.armHome);
    r.now += 6000;
    a = r.tick();
    CHECK(r.f.state() == State::FAILSAFE && !a.outputOn);       // khong tu bat AUTO
    a = r.cmd(&Inputs::cmdClear);
    CHECK(r.f.state() == State::MANUAL && a.resyncHome && a.outputOn);
  }

  std::printf("\nBao phu phep chuyen:");
  int missing = 0;
  for (int t = 1; t <= 18; t++) {
    if (g_cov.count(t)) std::printf(" T%d", t);
    else { std::printf(" [thieu T%d]", t); missing++; }
  }
  std::printf("\n%d/%d kiem tra dat, %d/18 phep chuyen da chay\n", g_checks - g_fail, g_checks, 18 - missing);
  return (g_fail || missing) ? 1 : 0;
}
