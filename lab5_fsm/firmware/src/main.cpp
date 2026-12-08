/*
 * Lab 5 CE212 - Thuc hanh ve nha: code khung FSM cho de tai tay may EEZYbotARM Mk2 phan loai nap chai.
 *
 * Loi FSM: sort_fsm.h (thuan C++, kiem thu tren PC bang test/test_fsm.cpp).
 * File nay la lop "keo" Arduino: doc lenh Serial, doc ly do reset, Watchdog Timer (esp_task_wdt),
 * va lop phan cung hw:: . Ban khung nay chay GIA LAP (LAB5_SIM = 1) tren ESP32-DevKitC-32D tran,
 * khong can tay may hay GY-33. Cot "Firmware that" trong tung ham hw:: chi ra ham tuong ung trong
 * eezybot_mk2_sim/firmware de ghep vao sau.
 *
 * Failsafe:
 *   - Reset bat thuong (TASK_WDT, INT_WDT, WDT, PANIC, BROWNOUT): firmware that luc khoi dong coi tay dang o Home
 *     va phat xung Home ngay (arm.cpp, Arm::begin). Neu reset xay ra giua chu trinh, servo se nhay ve Home voi toc
 *     do toi da ma khong qua quy dao double-S. Ban nay vao FAILSAFE va KHONG phat xung cho toi khi nguoi van hanh
 *     dat tay ve Home va go "FAULT CLEAR". AUTO BOOT bi bo qua o lan khoi dong nay.
 *   - Cam bien tra gia tri vo ly 3 lan lien tiep (loi I2C hoac C < 1) -> FAILSAFE, tay giu o Home.
 *   - Loi IK / gioi han khop trong chu trinh -> FAILSAFE, giu tu the cuoi.
 *   - "ARM OFF" -> FAILSAFE, ngung xung servo.
 *
 * Watchdog: TWDT 3 s, theo doi loopTask va task chuyen dong 20 ms. Mot lan do mau chan loop() ~0,78 s
 * nen 3 s du du tru. Lenh "HANG LOOP" / "HANG MOTION" treo co y de kiem tra watchdog.
 *
 * Serial 115200. Lenh: HELP, STATUS, AUTO 1|0, AUTO BOOT 1|0, ARM SORT <GREEN|RED|WHITE|REJECT>, ARM HOME,
 *   ARM OFF, FAULT CLEAR, SIM CAP <GREEN|RED|WHITE|UNKNOWN|NONE> [C], SIM I2C 0|1, SIM IKFAIL, SIM ARMMS <ms>,
 *   HANG LOOP|MOTION.
 */
#include <Arduino.h>
#include <Preferences.h>
#include <esp_idf_version.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "sort_fsm.h"

#ifndef LAB5_SIM
#define LAB5_SIM 1
#endif
#if !LAB5_SIM
#error "Ban khung chi co lop gia lap. Ghep hw:: voi eezybot_mk2_sim/firmware (xem chu thich tung ham) roi bo dong nay."
#endif

#define FW_VERSION "lab5_fsm v1.0"

using namespace lab5;

static const uint32_t WDT_TIMEOUT_S = 3;
static const uint32_t MOTION_PERIOD_MS = 20;   // = chu ky task chuyen dong firmware that

// ------------------------------------------------------------------ lop phan cung (gia lap)
namespace hw {

volatile bool g_busy = false, g_done = false, g_ok = true, g_failNext = false;
volatile bool g_output = true, g_hangMotion = false;
volatile uint32_t g_remainMs = 0;
uint32_t g_sortMs = 3000;          // thoi gian mot chu trinh gia lap (that: 8,77 s ngan / 9,70 s vut bo, mo phong)
Label g_simLabel = Label::NO_CAP;
float g_simC = 243.0f;             // C tram trong (model 30/11: C_empty = 243,02)
bool g_simI2cOk = true;

// Firmware that: ColorClassifier::begin() / sensorOk() / hasModel().
bool sensorOk() { return g_simI2cOk; }
bool hasModel() { return true; }

// Firmware that: color_console::classifyAndPrint() + RawMeas.ok (ColorClassifier::classify(&raw)).
Meas measure() {
  delay(300 + 4 * 120);            // settle 300 ms + 5 lan doc cach 120 ms, giong model navg = 5
  Meas m;
  m.ioOk = g_simI2cOk;
  m.label = g_simI2cOk ? g_simLabel : Label::UNKNOWN;
  m.c = g_simI2cOk ? g_simC : 0.0f;
  Serial.printf("CLS,%s,C=%.0f,io=%d\n", labelName(m.label), m.c, m.ioOk ? 1 : 0);
  return m;
}

// Firmware that: Arm::sortTo(bin) / Arm::goHome() (gui Req vao hang doi g_req).
void armStart(uint32_t ms) {
  g_ok = !g_failNext;
  g_failNext = false;
  g_remainMs = ms;
  g_done = false;
  g_busy = true;
}
void armSort(Bin b) { Serial.printf("# ARM SORT %s\n", binName(b)); armStart(g_sortMs); }
void armHome() { armStart(600); }
// Firmware that: Arm::busy().
bool armBusy() { return g_busy; }
// Firmware that: Arm::update() nhan Msg MSG_DONE, status = g_seq.error() (OK hoac LIM_*, OUT_OF_REACH ...).
bool armDone(bool& ok) {
  if (!g_done) return false;
  g_done = false;
  ok = g_ok;
  Serial.printf("ARM DONE status=%s\n", ok ? "OK" : "LIM_ELBOW");
  return true;
}
// Firmware that: Sequencer::fail() da giu tu the cuoi; o day chi ngung dem thoi gian.
void holdPose() { g_remainMs = 0; g_busy = false; }
// Firmware that: g_outReq = false (ServoPwm::off(), duty 0) / g_outReq = true.
void setOutput(bool on) { g_output = on; }
// Firmware that: g_seq.reset(motion::homeJoint(), motion::gripOpenDeg()).
void resyncHome() {
  g_remainMs = 0; g_busy = false; g_done = false;   // bo chu trinh dang do (neu co)
  Serial.println("# resync: coi tay dang o Home");
}

// Task chuyen dong 20 ms (firmware that: motionTask, uu tien 3, loi 1), dang ky voi TWDT.
void motionTask(void*) {
  esp_task_wdt_add(nullptr);
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(MOTION_PERIOD_MS));
    while (g_hangMotion) { }        // treo co y: TWDT reset sau WDT_TIMEOUT_S
    esp_task_wdt_reset();
    if (g_busy && g_output) {
      if (g_remainMs > MOTION_PERIOD_MS) g_remainMs -= MOTION_PERIOD_MS;
      else { g_remainMs = 0; g_busy = false; g_done = true; }
    }
  }
}

}  // namespace hw

// ------------------------------------------------------------------ NVS AUTO BOOT (giong Sorter)
static bool loadAutoBoot() {
  Preferences p;
  bool v = false;
  if (p.begin("sorter", true)) { v = p.getBool("autoboot", false); p.end(); }
  return v;
}
static void saveAutoBoot(bool on) {
  Preferences p;
  if (p.begin("sorter", false)) { p.putBool("autoboot", on); p.end(); }
  Serial.printf("OK AUTO BOOT %d\n", on ? 1 : 0);
}

// ------------------------------------------------------------------ watchdog + ly do reset
static void wdtInit() {
#if ESP_IDF_VERSION_MAJOR >= 5
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = WDT_TIMEOUT_S * 1000;
  cfg.idle_core_mask = 0;
  cfg.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
#else
  esp_task_wdt_init(WDT_TIMEOUT_S, true);  // IDF 4.4: da khoi tao thi chi cap nhat timeout va panic
#endif
  esp_task_wdt_add(nullptr);               // loopTask
}

static const char* resetName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_EXT: return "EXT";
    case ESP_RST_SW: return "SW";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT: return "WDT";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    default: return "OTHER";
  }
}
static bool isAbnormal(esp_reset_reason_t r) {
  return r == ESP_RST_PANIC || r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT || r == ESP_RST_WDT ||
         r == ESP_RST_BROWNOUT;
}

// ------------------------------------------------------------------ FSM + lenh Serial
static SortFsm fsm;
static bool g_autoBoot = false;
static bool g_abnormal = false;
static Inputs g_ev;                 // su kien gom trong mot vong loop()
static char g_line[96];
static size_t g_len = 0;

static void printHelp() {
  Serial.println("# HELP | STATUS | AUTO 1|0 | AUTO BOOT 1|0 | ARM SORT <bin> | ARM HOME | ARM OFF | FAULT CLEAR");
  Serial.println("# SIM CAP <GREEN|RED|WHITE|UNKNOWN|NONE> [C] | SIM I2C 0|1 | SIM IKFAIL | SIM ARMMS <ms>");
  Serial.println("# HANG LOOP | HANG MOTION   (kiem tra watchdog)");
}

static Label parseLabel(const char* s) {
  if (!strcmp(s, "GREEN")) return Label::GREEN;
  if (!strcmp(s, "RED")) return Label::RED;
  if (!strcmp(s, "WHITE")) return Label::WHITE;
  if (!strcmp(s, "UNKNOWN")) return Label::UNKNOWN;
  return Label::NO_CAP;
}

static void handleLine(char* line) {
  char* tok[6];
  int n = 0;
  for (char* p = strtok(line, " \t"); p && n < 6; p = strtok(nullptr, " \t")) {
    for (char* c = p; *c; c++) *c = (char)toupper((unsigned char)*c);
    tok[n++] = p;
  }
  if (n == 0) return;
  g_ev.cmdAny = true;
  const char* a = tok[0];
  const char* b = n > 1 ? tok[1] : "";
  if (!strcmp(a, "HELP")) printHelp();
  else if (!strcmp(a, "AUTO") && !strcmp(b, "BOOT") && n > 2) { g_autoBoot = atoi(tok[2]) != 0; saveAutoBoot(g_autoBoot); }
  else if (!strcmp(a, "AUTO") && n > 1) { if (atoi(b)) g_ev.cmdAutoOn = true; else g_ev.cmdAutoOff = true; }
  else if (!strcmp(a, "ARM") && !strcmp(b, "OFF")) g_ev.cmdEstop = true;
  else if (!strcmp(a, "ARM") && (!strcmp(b, "SORT") || !strcmp(b, "HOME"))) {
    // Lenh tay chi hop le o MANUAL va khi tay ranh (giong ERR ARM_BUSY cua firmware that).
    if (fsm.state() != State::MANUAL || hw::armBusy()) { Serial.println("ERR ARM_NOT_ALLOWED"); return; }
    if (!strcmp(b, "HOME")) hw::armHome();
    else {
      Label l = parseLabel(n > 2 ? tok[2] : "");
      Bin bin = l == Label::GREEN ? Bin::GREEN : l == Label::RED ? Bin::RED : l == Label::WHITE ? Bin::WHITE : Bin::REJECT;
      hw::armSort(bin);
    }
  }
  else if (!strcmp(a, "FAULT") && !strcmp(b, "CLEAR")) g_ev.cmdClear = true;
  else if (!strcmp(a, "SIM") && !strcmp(b, "CAP") && n > 2) {
    hw::g_simLabel = parseLabel(tok[2]);
    hw::g_simC = n > 3 ? (float)atof(tok[3]) : (hw::g_simLabel == Label::NO_CAP ? 243.0f : 420.0f);
  }
  else if (!strcmp(a, "SIM") && !strcmp(b, "I2C") && n > 2) hw::g_simI2cOk = atoi(tok[2]) != 0;
  else if (!strcmp(a, "SIM") && !strcmp(b, "IKFAIL")) hw::g_failNext = true;
  else if (!strcmp(a, "SIM") && !strcmp(b, "ARMMS") && n > 2) hw::g_sortMs = (uint32_t)atol(tok[2]);
  else if (!strcmp(a, "HANG") && !strcmp(b, "MOTION")) { Serial.println("# treo task chuyen dong..."); hw::g_hangMotion = true; }
  else if (!strcmp(a, "HANG")) { Serial.println("# treo loop()..."); Serial.flush(); for (;;) { } }
  else if (!strcmp(a, "STATUS")) {
    Serial.printf("STATUS,fw=%s,state=%s,fault=%s,auto=%d,autoboot=%d,output=%d,green=%lu,red=%lu,white=%lu,reject=%lu\n",
                  FW_VERSION, stateName(fsm.state()), faultName(fsm.fault()), fsm.autoReq() ? 1 : 0, g_autoBoot ? 1 : 0,
                  hw::g_output ? 1 : 0, (unsigned long)fsm.count(Bin::GREEN), (unsigned long)fsm.count(Bin::RED),
                  (unsigned long)fsm.count(Bin::WHITE), (unsigned long)fsm.count(Bin::REJECT));
  }
  else Serial.println("ERR UNKNOWN_CMD");
}

static void readSerial() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') { g_line[g_len] = '\0'; handleLine(g_line); g_len = 0; }
    else if (g_len < sizeof(g_line) - 1) g_line[g_len++] = ch;
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);
  const esp_reset_reason_t rr = esp_reset_reason();
  g_abnormal = isAbnormal(rr);
  g_autoBoot = loadAutoBoot();
  hw::setOutput(!g_abnormal);       // reset bat thuong: khong phat xung tu nhip dau tien
  wdtInit();
  xTaskCreatePinnedToCore(hw::motionTask, "motion", 4096, nullptr, 3, nullptr, 1);
  Serial.printf("#BOOT %s reset=%s autoboot=%d wdt=%lus\n", FW_VERSION, resetName(rr), g_autoBoot ? 1 : 0,
                (unsigned long)WDT_TIMEOUT_S);
  printHelp();
}

void loop() {
  esp_task_wdt_reset();
  g_ev = Inputs();
  readSerial();

  Inputs in = g_ev;
  in.now = millis();
  in.abnormalReset = g_abnormal;
  in.autoBoot = g_autoBoot;
  in.sensorOk = hw::sensorOk();
  in.hasModel = hw::hasModel();
  in.armBusy = hw::armBusy();
  in.armDone = hw::armDone(in.armOk);
  static bool pending = false;
  static Meas pendingMeas;
  in.hasMeas = pending;
  in.meas = pendingMeas;
  pending = false;

  const State from = fsm.state();
  const Actions a = fsm.step(in);
  if (a.transition) Serial.printf("# T%u %s -> %s\n", a.transition, stateName(from), stateName(fsm.state()));
  if (a.msg) Serial.printf("# %s\n", a.msg);

  hw::setOutput(a.outputOn);
  if (a.holdPose) hw::holdPose();
  if (a.resyncHome) hw::resyncHome();
  if (a.armHome) hw::armHome();
  if (a.armSort) hw::armSort(a.bin);
  if (a.measure) { pendingMeas = hw::measure(); pending = true; }
  delay(5);
}
