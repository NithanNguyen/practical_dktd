// sort_fsm.h - Lab 5 CE212: may trang thai (FSM) cho de tai tay may EEZYbotARM Mk2 phan loai nap chai theo mau.
//
// Loi FSM thuan C++ (khong phu thuoc Arduino) -> bien dich duoc ca tren ESP32 lan tren PC (test/test_fsm.cpp).
// Bo trang thai va dieu kien chuyen lay tu firmware that eezybot_mk2_sim/firmware (src/robot/sorter.cpp,
// arm.cpp, main.cpp) va bo sung trang thai FAILSAFE. Moi phep chuyen co ma T1..T18, dung ma trong so do trang thai.
//
//   INIT --T1--> FAILSAFE         reset bat thuong (watchdog / panic / sut ap): KHONG phat xung servo
//   INIT --T2--> BOOT_WAIT        reset binh thuong, AUTO BOOT = 1
//   INIT --T3--> MANUAL           reset binh thuong, AUTO BOOT = 0
//   BOOT_WAIT --T4--> MANUAL      co lenh Serial trong 5 s (huy tu bat AUTO)
//   BOOT_WAIT --T5--> AUTO_WAIT   het 5 s, co cam bien + model
//   BOOT_WAIT --T6--> MANUAL      het 5 s, thieu cam bien hoac model (ERR AUTO_REFUSED)
//   MANUAL --T7--> AUTO_WAIT      "AUTO 1", co cam bien + model
//   AUTO_WAIT --T8--> AUTO_CONFIRM      phep do hop le, nhan != NO_CAP (n = 1)
//   AUTO_CONFIRM --T9--> AUTO_WAIT      nhan = NO_CAP (nap bi nhac ra)
//   AUTO_CONFIRM --T10--> AUTO_CONFIRM  cung nhan va |C - C_truoc| <= 3 % -> n++, nguoc lai n = 1
//   AUTO_CONFIRM --T11--> AUTO_SORT     n = 3: chon ngan (UNKNOWN -> REJECT), goi gap - tha
//   AUTO_SORT --T12--> AUTO_WAIT        ARM DONE status = OK, AUTO van bat
//   AUTO_SORT --T13--> MANUAL           ARM DONE status = OK, da nhan "AUTO 0" trong luc gap
//   AUTO_WAIT/AUTO_CONFIRM --T14--> MANUAL     "AUTO 0"
//   AUTO_WAIT/AUTO_CONFIRM --T15--> FAILSAFE   SENSOR_N phep do lien tiep khong hop le (loi I2C, RGBC = 0)
//   MANUAL/AUTO_SORT --T16--> FAILSAFE         ARM DONE status != OK (loi IK / gioi han khop)
//   moi trang thai tru INIT --T17--> FAILSAFE  "ARM OFF" (dung khan bang phan mem)
//   FAILSAFE --T18--> MANUAL      "FAULT CLEAR" va nguyen nhan da het (khong bao gio quay thang ve AUTO)
#pragma once
#include <stdint.h>

namespace lab5 {

enum class State : uint8_t { INIT, BOOT_WAIT, MANUAL, AUTO_WAIT, AUTO_CONFIRM, AUTO_SORT, FAILSAFE };
enum class Fault : uint8_t { NONE, ABNORMAL_RESET, SENSOR, MOTION, ESTOP };
// Cung thu tu voi colormath::Label va Bin cua firmware that.
enum class Label : uint8_t { GREEN = 0, RED = 1, WHITE = 2, UNKNOWN = 3, NO_CAP = 4 };
enum class Bin : uint8_t { GREEN = 0, RED = 1, WHITE = 2, REJECT = 3 };

inline const char* stateName(State s) {
  switch (s) {
    case State::INIT: return "INIT";
    case State::BOOT_WAIT: return "BOOT_WAIT";
    case State::MANUAL: return "MANUAL";
    case State::AUTO_WAIT: return "AUTO_WAIT";
    case State::AUTO_CONFIRM: return "AUTO_CONFIRM";
    case State::AUTO_SORT: return "AUTO_SORT";
    case State::FAILSAFE: return "FAILSAFE";
  }
  return "?";
}
inline const char* faultName(Fault f) {
  switch (f) {
    case Fault::NONE: return "NONE";
    case Fault::ABNORMAL_RESET: return "ABNORMAL_RESET";
    case Fault::SENSOR: return "SENSOR";
    case Fault::MOTION: return "MOTION";
    case Fault::ESTOP: return "ESTOP";
  }
  return "?";
}
inline const char* labelName(Label l) {
  static const char* n[] = {"GREEN", "RED", "WHITE", "UNKNOWN", "NO_CAP"};
  return n[(int)l];
}
inline const char* binName(Bin b) {
  static const char* n[] = {"GREEN", "RED", "WHITE", "REJECT"};
  return n[(int)b];
}

// Ket qua mot lan do mau (ColorClassifier::classify + RawMeas.ok cua firmware that).
struct Meas {
  bool ioOk;     // false: loi I2C (GY33::readRaw that bai)
  Label label;
  float c;       // kenh C trung binh
};

// Dau vao moi lan goi step(). Cac co "su kien" chi dung trong mot lan goi.
struct Inputs {
  uint32_t now = 0;              // ms
  bool abnormalReset = false;    // chi doc o INIT (esp_reset_reason)
  bool autoBoot = false, sensorOk = false, hasModel = false;
  bool armBusy = false;
  // su kien
  bool cmdAny = false;           // co mot dong lenh Serial bat ky
  bool cmdAutoOn = false, cmdAutoOff = false, cmdEstop = false, cmdClear = false;
  bool hasMeas = false;
  Meas meas = {true, Label::NO_CAP, 0.0f};
  bool armDone = false;
  bool armOk = true;             // status cua ARM DONE
};

// Hanh dong FSM yeu cau lop phan cung thuc hien sau lan goi step().
struct Actions {
  bool measure = false;          // do mot lan (~0,78 s), ket qua dua vao Inputs lan sau
  bool armHome = false;          // ve Home theo quy dao double-S roi mo kep
  bool armSort = false;
  Bin bin = Bin::REJECT;
  bool holdPose = false;         // dung chu trinh, giu xung tu the cuoi
  bool outputOn = true;          // false: ngung phat xung servo
  bool resyncHome = false;       // coi tay dang o Home (nguoi van hanh da dat tay ve Home) roi bat lai xung
  uint8_t transition = 0;        // ma Tn cua phep chuyen vua xay ra, 0 neu khong chuyen
  const char* msg = nullptr;     // thong bao cho Serial
};

class SortFsm {
 public:
  static const uint32_t AUTOSTART_DELAY_MS = 5000;  // = Sorter::AUTOSTART_DELAY_MS
  static const uint32_t POLL_MS = 500;              // = Sorter::POLL_MS
  static const uint8_t STABLE_N = 3;                // = Sorter::STABLE_N
  static constexpr float STABLE_C_TOL = 0.03f;      // = Sorter::STABLE_C_TOL
  static const uint8_t SENSOR_N = 3;                // so phep do khong hop le lien tiep -> FAILSAFE
  static constexpr float C_MIN = 1.0f;              // C < 1 khi LED bat -> gia tri vo ly (GIA DINH)

  State state() const { return _s; }
  Fault fault() const { return _fault; }
  bool autoReq() const { return _autoReq; }
  uint32_t count(Bin b) const { return _count[(int)b]; }

  Actions step(const Inputs& in) {
    Actions a;
    a.outputOn = _outputOn;
    // T17: dung khan phan mem uu tien cao nhat, tu moi trang thai tru INIT va FAILSAFE.
    if (in.cmdEstop && _s != State::INIT && _s != State::FAILSAFE) {
      enterFault(a, Fault::ESTOP, 17);
      return a;
    }
    switch (_s) {
      case State::INIT:
        if (in.abnormalReset) {
          enterFault(a, Fault::ABNORMAL_RESET, 1);  // khong biet tay dang o dau -> khong phat xung
        } else if (in.autoBoot) {
          _startAt = in.now + AUTOSTART_DELAY_MS;
          a.armHome = true;
          go(a, State::BOOT_WAIT, 2, "AUTO BOOT 1: tu bat AUTO sau 5 s, gui lenh bat ky de huy");
        } else {
          a.armHome = true;
          go(a, State::MANUAL, 3, "READY, AUTO = 0");
        }
        break;

      case State::BOOT_WAIT:
        if (in.cmdAny) {
          go(a, State::MANUAL, 4, "AUTO BOOT: da huy vi co lenh Serial");
        } else if ((int32_t)(in.now - _startAt) >= 0) {
          if (canAuto(in)) startAuto(a, 5);
          else go(a, State::MANUAL, 6, "ERR AUTO_REFUSED (thieu cam bien hoac model)");
        }
        break;

      case State::MANUAL:
        if (in.armDone && !in.armOk) {
          enterFault(a, Fault::MOTION, 16);
        } else if (in.cmdAutoOn) {
          if (canAuto(in)) startAuto(a, 7);
          else a.msg = "ERR AUTO_REFUSED (thieu cam bien hoac model)";
        }
        break;

      case State::AUTO_WAIT:
      case State::AUTO_CONFIRM:
        if (in.cmdAutoOff) {
          _autoReq = false;
          go(a, State::MANUAL, 14, "OK AUTO 0");
          break;
        }
        if (in.hasMeas) {
          onMeas(a, in.meas);
          if (_s != State::AUTO_WAIT && _s != State::AUTO_CONFIRM) break;  // T11 / T15
        }
        if (!in.armBusy) {  // khong do khi tay dang ve Home (giong Sorter::update)
          if (_s == State::AUTO_CONFIRM) {
            a.measure = true;                                   // dang xac nhan -> do lien tiep
          } else if (in.now - _lastPoll >= POLL_MS) {
            a.measure = true;                                   // tram trong -> moi POLL_MS do mot lan
            _lastPoll = in.now;
          }
        }
        break;

      case State::AUTO_SORT:
        if (in.cmdAutoOff) {
          _autoReq = false;               // chu trinh dang chay duoc lam tron roi moi ve MANUAL
          a.msg = "OK AUTO 0 (lam xong chu trinh hien tai)";
        }
        if (in.armDone) {
          if (!in.armOk) enterFault(a, Fault::MOTION, 16);
          else if (_autoReq) go(a, State::AUTO_WAIT, 12, "ARM DONE OK");
          else go(a, State::MANUAL, 13, "ARM DONE OK, AUTO = 0");
        }
        break;

      case State::FAILSAFE:
        a.holdPose = (_fault == Fault::MOTION);
        if (in.cmdEstop && _outputOn) {      // dang FAILSAFE van cho dung khan: ngung xung, vi tri coi nhu chua biet
          _fault = Fault::ESTOP;
          _outputOn = false;
          a.outputOn = false;
          a.holdPose = false;
          a.msg = "FAILSAFE ESTOP: ngung xung servo";
          break;
        }
        if (in.cmdClear) {
          if (_fault == Fault::SENSOR && !in.sensorOk) {
            a.msg = "ERR FAULT_ACTIVE SENSOR (GY-33 chua phan hoi)";
            break;
          }
          if (_fault == Fault::MOTION) {
            a.armHome = true;                                   // vi tri lenh da biet -> ve Home co quy dao
          } else if (_fault == Fault::ESTOP || _fault == Fault::ABNORMAL_RESET) {
            a.resyncHome = true;                                // nguoi van hanh da dat tay ve Home
            _outputOn = true;
            a.outputOn = true;
          }
          _fault = Fault::NONE;
          go(a, State::MANUAL, 18, "OK FAULT CLEAR -> MANUAL (AUTO = 0)");
        }
        break;
    }
    return a;
  }

 private:
  static bool canAuto(const Inputs& in) { return in.sensorOk && in.hasModel; }

  void go(Actions& a, State to, uint8_t t, const char* msg) {
    _s = to;
    a.transition = t;
    if (msg) a.msg = msg;
  }

  void startAuto(Actions& a, uint8_t t) {
    _autoReq = true;
    _stableN = 0;
    _sensorErr = 0;
    a.armHome = true;
    go(a, State::AUTO_WAIT, t, "OK AUTO 1");
  }

  void enterFault(Actions& a, Fault f, uint8_t t) {
    _fault = f;
    _autoReq = false;
    _stableN = 0;
    a.holdPose = (f == Fault::MOTION);
    if (f == Fault::ESTOP || f == Fault::ABNORMAL_RESET) _outputOn = false;
    a.outputOn = _outputOn;
    go(a, State::FAILSAFE, t, nullptr);
    a.msg = f == Fault::ABNORMAL_RESET ? "FAILSAFE ABNORMAL_RESET: khong phat xung, dat tay ve Home roi FAULT CLEAR"
          : f == Fault::SENSOR         ? "FAILSAFE SENSOR: cam bien tra gia tri vo ly, tay giu o Home"
          : f == Fault::MOTION         ? "FAILSAFE MOTION: loi IK/gioi han, giu tu the cuoi"
                                       : "FAILSAFE ESTOP: ngung xung servo";
  }

  void onMeas(Actions& a, const Meas& m) {
    const bool plausible = m.ioOk && m.c >= C_MIN;
    if (!plausible) {
      _stableN = 0;
      if (++_sensorErr >= SENSOR_N) enterFault(a, Fault::SENSOR, 15);
      return;
    }
    _sensorErr = 0;
    if (m.label == Label::NO_CAP) {
      _stableN = 0;
      if (_s == State::AUTO_CONFIRM) go(a, State::AUTO_WAIT, 9, nullptr);
      return;
    }
    const bool same = _stableN > 0 && m.label == _candLabel && _candC > 0.0f &&
                      (m.c - _candC <= STABLE_C_TOL * _candC) && (_candC - m.c <= STABLE_C_TOL * _candC);
    _stableN = same ? (uint8_t)(_stableN + 1) : 1;
    _candLabel = m.label;
    _candC = m.c;
    if (_s == State::AUTO_WAIT) {
      go(a, State::AUTO_CONFIRM, 8, nullptr);
      return;
    }
    if (_stableN < STABLE_N) {
      a.transition = 10;  // tu chuyen ve AUTO_CONFIRM
      return;
    }
    _stableN = 0;
    a.armSort = true;
    a.bin = m.label == Label::GREEN ? Bin::GREEN
          : m.label == Label::RED   ? Bin::RED
          : m.label == Label::WHITE ? Bin::WHITE
                                    : Bin::REJECT;  // UNKNOWN -> vung vut bo + bao loi
    _count[(int)a.bin]++;
    go(a, State::AUTO_SORT, 11, a.bin == Bin::REJECT ? "ERR UNKNOWN_COLOR -> REJECT" : "SORT");
  }

  State _s = State::INIT;
  Fault _fault = Fault::NONE;
  bool _autoReq = false;
  bool _outputOn = true;
  uint32_t _startAt = 0, _lastPoll = 0;
  uint8_t _stableN = 0, _sensorErr = 0;
  Label _candLabel = Label::NO_CAP;
  float _candC = 0.0f;
  uint32_t _count[4] = {0, 0, 0, 0};
};

}  // namespace lab5
