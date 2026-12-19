// host_sim.cpp - run the REAL firmware (dc_motor_pid.ino) on a PC against a simulated
// motor, L298N and quadrature encoder.  Used to check the firmware logic and to
// compare it sample-by-sample with phase2/analysis/dcmotor.py.
//
//   g++ -O2 -std=c++17 -I. host_sim.cpp -o host_sim
//   ./host_sim <plant: linear|hw> <t_end_s> "<ms>:<cmd>;<ms>:<cmd>;..."  > out.txt
//
// The plant models are the same as in dcmotor.py:
//   linear : Phase 1 model  dead zone [-45,55] -> Kdr -> 51.10/(s(s+14.95))
//   hw     : data-driven L298N model  dw/dt = A|D|(wmax sgn D - w) - Coulomb friction
#include "Arduino.h"
#include <deque>
#include <vector>
#include <iostream>
#include <sstream>

// ---------------- virtual hardware ----------------
static unsigned long long g_us = 0;          // virtual time [us]
static int g_pinOut[32] = {0};
static int g_pinIn[32]  = {1};
static int g_pwm[32]    = {0};
static void (*g_isr[2])() = {nullptr, nullptr};
static int g_isrMode[2] = {0, 0};
static std::deque<char> g_rx;
static std::string g_tx;

void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t pin, uint8_t val) { g_pinOut[pin] = val; }
int  digitalRead(uint8_t pin) { return g_pinIn[pin]; }
void analogWrite(uint8_t pin, int val) { g_pwm[pin] = val; }
unsigned long millis() { return (unsigned long)(g_us / 1000ULL); }
unsigned long micros() { return (unsigned long)g_us; }
void noInterrupts() {}
void interrupts() {}
int  digitalPinToInterrupt(uint8_t pin) { return pin == 2 ? 0 : (pin == 3 ? 1 : -1); }
void attachInterrupt(int irq, void (*isr)(), int mode) { g_isr[irq] = isr; g_isrMode[irq] = mode; }

HostSerial Serial;
int HostSerial::available() { return (int)g_rx.size(); }
int HostSerial::read() { if (g_rx.empty()) return -1; char c = g_rx.front(); g_rx.pop_front(); return c; }
void HostSerial::print(const char *s) { g_tx += s; }
void HostSerial::print(char c) { g_tx += c; }
void HostSerial::print(int v) { g_tx += std::to_string(v); }
void HostSerial::print(long v) { g_tx += std::to_string(v); }
void HostSerial::print(unsigned int v) { g_tx += std::to_string(v); }
void HostSerial::print(unsigned long v) { g_tx += std::to_string(v); }
void HostSerial::print(double v, int digits) { char b[64]; snprintf(b, sizeof b, "%.*f", digits, v); g_tx += b; }

// ---------------- the firmware under test ----------------
#include "../dc_motor_pid/dc_motor_pid.ino"

// ---------------- plant ----------------
static const double RAD2DEG = 180.0 / M_PI;
static const double R_A = 4.0571, K_M = 0.007420, J_M = 1.0527e-6, B_M = 2.1671e-6, N_G = 374.0 / 11.0;
static const double A_POLE = (R_A * B_M + K_M * K_M) / (R_A * J_M);
static const double B_GAIN = K_M / (N_G * R_A * J_M);
static const double KDR = 10.0 / 255.0;
static double th = 0.0, w = 0.0;            // output shaft angle [rad] and speed [rad/s]
static bool g_hw = false;
// hw-like parameters (dcmotor.HwLikeParams)
static const double HA = 16.47, HWMAX = 24.47, HC = 74.0, BRKF = 55.0, BRKR = 45.0, KINR = 45.0 / 55.0;

static int driverPwm() {                    // signed PWM seen by the motor
  int duty = g_pwm[PIN_ENA];
  int in1 = g_pinOut[PIN_IN1], in2 = g_pinOut[PIN_IN2];
  if (in1 && !in2) return duty;
  if (!in1 && in2) return -duty;
  return 0;
}

static void plantLinear(double pwm, double h) {
  double u = pwm > 55 ? pwm - 55 : (pwm < -45 ? pwm + 45 : 0.0);
  double v = KDR * u, a = A_POLE, b = B_GAIN, ea = exp(-a * h), winf = b * v / a;
  th += w * (1 - ea) / a + winf * (h - (1 - ea) / a);
  w = w * ea + winf * (1 - ea);
}

static void plantHw(double pwm, double h) {
  double D = pwm / 255.0;
  double sf = BRKF / 255.0 * HA * HWMAX, sr = BRKR / 255.0 * HA * HWMAX;
  double cf = HC, cr = HC * KINR;
  int nsub = (int)llround(h / 1e-4); if (nsub < 1) nsub = 1;
  double dt = h / nsub;
  for (int i = 0; i < nsub; i++) {
    double drive = (D != 0) ? HA * fabs(D) * (HWMAX * (D > 0 ? 1 : -1) - w) : 0.0;
    double acc;
    if (w == 0.0) {
      if (drive > sf) acc = drive - cf;
      else if (drive < -sr) acc = drive + cr;
      else continue;
    } else {
      acc = drive - (w > 0 ? cf : -cr);
    }
    double wn = w + acc * dt;
    if (w != 0.0 && wn * w < 0.0) { th += 0.5 * w * dt; w = 0.0; continue; }
    th += 0.5 * (w + wn) * dt;
    w = wn;
  }
}

// ---------------- encoder edge generation ----------------
// physical x4 position q = round(theta * 1496/360) (same quantizer as dcmotor.py)
static long q_now = 0;
static const int QA[4] = {0, 1, 1, 0}, QB[4] = {0, 0, 1, 1};
static void setEncPins(long q) {
  int ph = (int)(((q % 4) + 4) % 4);
  g_pinIn[PIN_ENC_A] = QA[ph];
  g_pinIn[PIN_ENC_B] = QB[ph];
}
static void fire(int irq, int oldv, int newv) {
  if (!g_isr[irq]) return;
  int mode = g_isrMode[irq];
  if (mode == CHANGE || (mode == RISING && newv == 1 && oldv == 0) || (mode == FALLING && newv == 0 && oldv == 1))
    g_isr[irq]();
}
static void updateEncoder() {
  double x = th * RAD2DEG * (1496.0 / 360.0);
  long q = (x >= 0) ? (long)floor(x + 0.5) : -(long)floor(-x + 0.5);
  q *= DIRECTION;
  while (q_now != q) {
    long nq = q_now + (q > q_now ? 1 : -1);
    int a0 = g_pinIn[PIN_ENC_A], b0 = g_pinIn[PIN_ENC_B];
    setEncPins(nq);
    if (g_pinIn[PIN_ENC_A] != a0) fire(0, a0, g_pinIn[PIN_ENC_A]);
    if (g_pinIn[PIN_ENC_B] != b0) fire(1, b0, g_pinIn[PIN_ENC_B]);
    q_now = nq;
  }
}

static const unsigned SIM_DT_US = 20;
static void advanceHardware(unsigned us) {
  double pwm = driverPwm() * DIRECTION;
  double h = us * 1e-6;
  if (g_hw) plantHw(pwm, h); else plantLinear(pwm, h);
  g_us += us;
  updateEncoder();
}
void delay(unsigned long ms) {               // blocking delay keeps the physics running
  unsigned long long end = g_us + ms * 1000ULL;
  while (g_us < end) advanceHardware(SIM_DT_US);
}

static void flushTx() { if (!g_tx.empty()) { std::cout << g_tx; g_tx.clear(); } }

#include <thread>
#include <mutex>
#include <chrono>
#include <atomic>

// Real-time interactive mode: commands are read from stdin while the simulated
// board runs at wall-clock speed (used to test the GUI's Web Serial code path).
static int runRealtime(double tEnd) {
  std::mutex mx;
  std::deque<char> inbox;
  std::atomic<bool> eof(false);
  std::thread rd([&] {
    std::string line;
    while (std::getline(std::cin, line)) { std::lock_guard<std::mutex> lk(mx); for (char c : line) inbox.push_back(c); inbox.push_back('\n'); }
    eof = true;
  });
  rd.detach();
  setEncPins(0);
  setup();
  flushTx(); std::cout.flush();
  auto wall0 = std::chrono::steady_clock::now();
  while (g_us < (unsigned long long)(tEnd * 1e6)) {
    { std::lock_guard<std::mutex> lk(mx); while (!inbox.empty()) { g_rx.push_back(inbox.front()); inbox.pop_front(); } }
    loop();
    if (!g_tx.empty()) { std::cout << g_tx; g_tx.clear(); std::cout.flush(); }
    advanceHardware(SIM_DT_US);
    if (g_us % 1000 == 0) {                      // pace to wall clock every simulated ms
      auto target = wall0 + std::chrono::microseconds(g_us);
      std::this_thread::sleep_until(target);
    }
  }
  return 0;
}

int main(int argc, char **argv) {
  if (argc >= 3 && std::string(argv[1]) == "--realtime") { g_hw = argc > 3 && std::string(argv[3]) == "hw"; return runRealtime(atof(argv[2])); }
  if (argc < 3) { fprintf(stderr, "usage: host_sim linear|hw t_end_s [script]   |   host_sim --realtime t_end_s [linear|hw]\n"); return 1; }
  g_hw = std::string(argv[1]) == "hw";
  double tEnd = atof(argv[2]);
  std::vector<std::pair<unsigned long long, std::string>> script;
  if (argc > 3) {
    std::stringstream ss(argv[3]); std::string item;
    while (std::getline(ss, item, ';')) {
      auto p = item.find(':'); if (p == std::string::npos) continue;
      script.push_back({(unsigned long long)(atof(item.substr(0, p).c_str()) * 1000.0), item.substr(p + 1)});
    }
  }
  setEncPins(0);
  setup();
  flushTx();
  size_t si = 0;
  while (g_us < (unsigned long long)(tEnd * 1e6)) {
    while (si < script.size() && g_us >= script[si].first) {
      for (char c : script[si].second) g_rx.push_back(c);
      g_rx.push_back('\n');
      si++;
    }
    loop();
    flushTx();
    advanceHardware(SIM_DT_US);
  }
  flushTx();
  return 0;
}
