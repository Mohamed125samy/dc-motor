/*
 * ============================================================================
 *  dc_motor_pid.ino  -  Phase 2: closed-loop PID position control
 *  CSE 481 / CSE 371 Control Systems project (geared DC motor + L298N + encoder)
 * ============================================================================
 *
 *  What it does
 *  ------------
 *  Every Ts = 10 ms (fixed rate, micros() scheduler) the sketch
 *    1. reads the encoder count (quadrature decoding in two interrupts),
 *    2. converts set-point and position to counts:  e = (round(Ks*r) - count) / Ks   [deg]
 *    3. runs a discrete parallel PID:
 *         P_k = Kp e_k
 *         D_k = (D_{k-1} + Kd N (e_k - e_{k-1})) / (1 + N Ts)     filtered derivative (backward Euler)
 *         u_k = sat(P_k + I_k + D_k)                               PID output, limited
 *         I_{k+1} = I_k + Ki Ts e_k   (frozen while u is saturated in the same direction as e:
 *                                     "clamping" anti-windup)
 *    4. adds the dead-zone compensation (inverse of the driver/motor dead zone):
 *         PWM = u + DZC_FWD  if u > 0,   u - DZC_REV  if u < 0,   0  if u == 0
 *    5. writes PWM (sign -> IN1/IN2 direction, magnitude -> ENA duty).
 *
 *  The motor is ALWAYS driven by the PID output. There is no "if (|error| < x) stop" rule.
 *  At rest the PID output u is small but not exactly zero (a few PWM, mostly the integral
 *  term). With the compensation the driver then holds about 40-55 PWM, not more than the
 *  breakaway PWM (55 forward, 45 reverse), so friction holds the shaft. C0,0 switches the compensation off (pure PID).
 *
 *  Serial protocol (115200 baud, one ASCII command per line)
 *  ---------------------------------------------------------
 *   PC -> Arduino
 *     S<deg>               set-point in degrees, 0..180         e.g.  S90   S45.5
 *     K<kp>,<ki>,<kd>[,<N>] PID gains (and derivative filter)    e.g.  K8.54,4.2,0.28,250
 *     C<fwd>,<rev>         dead-zone compensation [PWM]         e.g.  C50,40   (C0,0 = off)
 *     E1 / E0              controller enable / disable (E0 = motor free, shaft can be turned by hand)
 *     Z                    zero: current position becomes 0 deg (set-point is set to 0)
 *     T1 / T0              telemetry stream on / off
 *     B                    breakaway (dead-zone) test: slow open-loop PWM ramp, reports B,<fwd>,<rev>
 *     ?                    print the configuration line (I,...)
 *   Arduino -> PC
 *     READY,<name>,<version>
 *     I,kp,ki,kd,N,dzcFwd,dzcRev,Ts_ms,CPR,decoding,enabled,setpoint
 *     D,t_ms,setpoint_deg,angle_deg,pwm,u_pid,i_term        (every control period, 100 Hz;
 *                                                           t_ms = sample index x 10 ms)
 *     B,<pwm_fwd>,<pwm_rev>
 *     E,<error message>
 *
 *  Matching files: phase2/analysis/dcmotor.py (Python replica of this loop) and
 *  phase2/matlab/build_closed_loop_model.m (Simulink model with the same blocks).
 * ============================================================================
 */

// ---------------------------------------------------------------------------
//  PIN MAP - CHECK AGAINST YOUR WIRING BEFORE UPLOADING
//  Default = Phase 1 report, Figure 2:  ENA <- D9 (PWM),  IN1 <- D7,  IN2 <- D8
//  (The Phase 1 logger sketch All.ino used ENA <- D6, IN1 <- D4, IN2 <- D5.
//   If your board is still wired that way, change the three numbers below.)
// ---------------------------------------------------------------------------
const uint8_t PIN_ENA   = 9;   // PWM-capable pin -> L298N ENA (remove the ENA jumper)
const uint8_t PIN_IN1   = 7;   // L298N IN1
const uint8_t PIN_IN2   = 8;   // L298N IN2
const uint8_t PIN_ENC_A = 2;   // encoder channel A (INT0)
const uint8_t PIN_ENC_B = 3;   // encoder channel B (INT1)

// Rotation sense. +1: angles grow in the direction the shaft turns for positive PWM
// (as in Phase 1).  -1 mirrors motor AND encoder together, e.g. to match your
// protractor print; the feedback sign stays correct either way.
// Troubleshooting: if the motor spins away at the first set-point, the encoder counts
// the wrong way relative to the motor -> swap encoder wires A/B (or the two motor wires).
#ifndef DIRECTION_SIGN
#define DIRECTION_SIGN +1
#endif
const int DIRECTION = DIRECTION_SIGN;

// ---------------------------------------------------------------------------
//  ENCODER
//  4 = full quadrature (every edge of A and B)  -> 1496 counts/rev, 0.24 deg resolution
//  1 = rising edge of A only (as in Phase 1)     ->  374 counts/rev, 0.96 deg resolution
// ---------------------------------------------------------------------------
#ifndef ENC_DECODING
#define ENC_DECODING 4
#endif
const float CPR_X1 = 374.0;                       // 11 PPR x 34 gear ratio (Phase 1)
const float CPR    = CPR_X1 * ENC_DECODING;       // output-shaft counts per revolution
const float KS     = CPR / 360.0;                 // encoder gain Ks [counts/deg]

// ---------------------------------------------------------------------------
//  CONTROLLER (defaults = final design, phase2/analysis/zeros_design.py)
//  PID zeros at -30 and -0.5 1/s:  Kp = Kd * (30 + 0.5),  Ki = Kd * 30 * 0.5
// ---------------------------------------------------------------------------
float Kp = 8.54;         // [PWM / deg]
float Ki = 4.2;          // [PWM / (deg s)]
float Kd = 0.28;         // [PWM s / deg]
float Nf = 250.0;        // derivative filter coefficient [rad/s]
float dzcFwd = 50.0;     // dead-zone compensation, forward [PWM]  (~90 % of 55)
float dzcRev = 40.0;     // dead-zone compensation, reverse [PWM]  (~90 % of 45)

const unsigned long TS_US = 10000UL;   // control period 10 ms
const float TS = TS_US * 1e-6;         // [s]
const float SP_MIN = 0.0, SP_MAX = 180.0;
const float PWM_MAX = 255.0;

// ---------------------------------------------------------------------------
//  STATE
// ---------------------------------------------------------------------------
volatile long encCount = 0;   // written only by the encoder interrupts

float setpointDeg = 0.0;      // r  [deg]
long  setpointCnt = 0;        // round(Ks r)  [counts]
float iTerm = 0.0;            // integrator output I_k [PWM]
float dTerm = 0.0;            // filtered derivative D_{k-1} [PWM]
float ePrev = 0.0;            // e_{k-1} [deg]
float uPid  = 0.0;            // last PID output (before compensation) [PWM]
int   pwmOut = 0;             // last command written to the driver [-255..255]
bool  enabled = true;
bool  streaming = true;

unsigned long nextTick = 0;   // micros() of the next control step
unsigned long tick = 0;       // control steps since power-up (time stamp = tick * Ts)

char  rxBuf[48];
uint8_t rxLen = 0;

// ---------------------------------------------------------------------------
//  ENCODER INTERRUPTS
//  Forward rotation (positive PWM) gives the sequence AB = 00 -> 10 -> 11 -> 01 -> 00,
//  which counts UP, the same direction as the Phase 1 rising-edge rule
//  "A rises while B is LOW -> +1".
// ---------------------------------------------------------------------------
#if ENC_DECODING == 4
void isrEncA() {
  bool a = digitalRead(PIN_ENC_A), b = digitalRead(PIN_ENC_B);
  if (a != b) encCount++; else encCount--;
}
void isrEncB() {
  bool a = digitalRead(PIN_ENC_A), b = digitalRead(PIN_ENC_B);
  if (a == b) encCount++; else encCount--;
}
#else
void isrEncA() {                       // RISING edge of A only (Phase 1 convention)
  if (digitalRead(PIN_ENC_B) == LOW) encCount++; else encCount--;
}
#endif

long readCount() {
  noInterrupts();
  long c = encCount;
  interrupts();
  return DIRECTION * c;
}

// round half away from zero (same rule as MATLAB round / Simulink Rounding Function)
long roundHalfAway(float x) {
  return (x >= 0.0) ? (long)(x + 0.5) : -(long)(-x + 0.5);
}

// ---------------------------------------------------------------------------
//  DRIVER: sign -> direction pins, magnitude -> PWM duty on ENA
// ---------------------------------------------------------------------------
void setMotor(int pwm) {
  pwm = constrain(pwm, -255, 255) * DIRECTION;
  if (pwm > 0) {
    digitalWrite(PIN_IN1, HIGH);
    digitalWrite(PIN_IN2, LOW);
  } else if (pwm < 0) {
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, HIGH);
  } else {
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, LOW);
  }
  analogWrite(PIN_ENA, abs(pwm));
}

// ---------------------------------------------------------------------------
//  CONTROLLER
// ---------------------------------------------------------------------------
void resetController(float eNow) {
  iTerm = 0.0;
  dTerm = 0.0;
  ePrev = eNow;          // no derivative kick when the loop (re)starts
  uPid = 0.0;
}

float currentErrorDeg(long count) {
  return (float)(setpointCnt - count) / KS;
}

// One PID update; returns the PWM command (already compensated, saturated and rounded)
int pidUpdate(float e) {
  float p = Kp * e;
  float d = (dTerm + Kd * Nf * (e - ePrev)) / (1.0 + Nf * TS);
  float uPre = p + iTerm + d;

  // PID output limits leave room for the dead-zone compensation, so the final
  // command spans exactly +/-255 and the anti-windup sees the real saturation.
  float uMax = PWM_MAX - dzcFwd;
  float uMin = -(PWM_MAX - dzcRev);
  float u = constrain(uPre, uMin, uMax);

  bool saturated = (u != uPre);
  bool clamp = saturated && (e * uPre > 0.0);   // integrating would push further into saturation
  if (!clamp) iTerm += Ki * TS * e;             // forward Euler: affects the NEXT output

  dTerm = d;
  ePrev = e;
  uPid = u;

  // dead-zone compensation (u == 0 -> 0, so zero PID output means zero drive)
  float cmd;
  if (u > 0.0)      cmd = u + dzcFwd;
  else if (u < 0.0) cmd = u - dzcRev;
  else              cmd = 0.0;
  cmd = constrain(cmd, -PWM_MAX, PWM_MAX);      // driver saturation
  return (int)roundHalfAway(cmd);               // 8-bit analogWrite resolution
}

void controlStep() {
  tick++;
  long c = readCount();
  float e = currentErrorDeg(c);
  if (enabled) {
    pwmOut = pidUpdate(e);
  } else {
    pwmOut = 0;
    resetController(e);
  }
  setMotor(pwmOut);

  if (streaming) {                    // telemetry AFTER the PWM update (no added delay)
    Serial.print(F("D,"));
    Serial.print(tick * (TS_US / 1000UL)); Serial.print(',');   // exact sample time [ms]
    Serial.print(setpointDeg, 2);     Serial.print(',');
    Serial.print((float)c / KS, 2);   Serial.print(',');
    Serial.print(pwmOut);             Serial.print(',');
    Serial.print(uPid, 1);            Serial.print(',');
    Serial.println(iTerm, 1);
  }
}

// ---------------------------------------------------------------------------
//  COMMANDS
// ---------------------------------------------------------------------------
void printInfo() {
  Serial.print(F("I,"));
  Serial.print(Kp, 4);      Serial.print(',');
  Serial.print(Ki, 4);      Serial.print(',');
  Serial.print(Kd, 4);      Serial.print(',');
  Serial.print(Nf, 1);      Serial.print(',');
  Serial.print(dzcFwd, 1);  Serial.print(',');
  Serial.print(dzcRev, 1);  Serial.print(',');
  Serial.print(TS_US / 1000UL); Serial.print(',');
  Serial.print(CPR, 0);     Serial.print(',');
  Serial.print(ENC_DECODING); Serial.print(',');
  Serial.print(enabled ? 1 : 0); Serial.print(',');
  Serial.println(setpointDeg, 2);
}

void setSetpoint(float deg) {
  setpointDeg = constrain(deg, SP_MIN, SP_MAX);
  setpointCnt = roundHalfAway(setpointDeg * KS);
}

// Parse up to n comma-separated numbers; returns how many were read
int parseNumbers(const char *s, float *out, int n) {
  int k = 0;
  while (*s && k < n) {
    char *end;
    double v = strtod(s, &end);
    if (end == s) break;
    out[k++] = (float)v;
    s = end;
    while (*s == ',' || *s == ' ') s++;
  }
  return k;
}

// Open-loop breakaway test: ramp PWM by 1 every 40 ms until the shaft moves >= 3 counts.
int breakawayPwm(int dir) {
  long c0 = readCount();
  for (int pwm = 0; pwm <= 150; pwm++) {
    setMotor(dir * pwm);
    for (int k = 0; k < 40; k++) {             // hold each PWM level for 40 ms
      delay(1);
      if (labs(readCount() - c0) >= 3) { setMotor(0); return pwm; }
    }
  }
  setMotor(0);
  return -1;                                   // did not move up to PWM 150
}

void runBreakawayTest() {
  bool wasEnabled = enabled;
  enabled = false;
  setMotor(0);
  delay(300);
  int fwd = breakawayPwm(+1);
  delay(500);
  int rev = breakawayPwm(-1);
  delay(300);
  Serial.print(F("B,")); Serial.print(fwd); Serial.print(','); Serial.println(rev);
  // hold the position reached after the test
  setSetpoint((float)readCount() / KS);
  resetController(currentErrorDeg(readCount()));
  enabled = wasEnabled;
  nextTick = micros() + TS_US;
}

void handleCommand(char *cmd) {
  float v[4];
  int n;
  switch (cmd[0]) {
    case 'S': case 's':
      if (parseNumbers(cmd + 1, v, 1) == 1) setSetpoint(v[0]);
      else Serial.println(F("E,usage S<deg>"));
      break;
    case 'K': case 'k':
      n = parseNumbers(cmd + 1, v, 4);
      if (n >= 3 && v[0] >= 0 && v[1] >= 0 && v[2] >= 0) {
        Kp = v[0]; Ki = v[1]; Kd = v[2];
        if (n == 4 && v[3] > 0) Nf = v[3];
        // keep the integral term so a gain change does not jolt the shaft
        printInfo();
      } else Serial.println(F("E,usage K<kp>,<ki>,<kd>[,<N>]"));
      break;
    case 'C': case 'c':
      if (parseNumbers(cmd + 1, v, 2) == 2 && v[0] >= 0 && v[1] >= 0 && v[0] < 200 && v[1] < 200) {
        dzcFwd = v[0]; dzcRev = v[1];
        printInfo();
      } else Serial.println(F("E,usage C<fwd>,<rev>"));
      break;
    case 'E': case 'e':
      if (cmd[1] == '1') { resetController(currentErrorDeg(readCount())); enabled = true; }
      else if (cmd[1] == '0') { enabled = false; setMotor(0); }
      printInfo();
      break;
    case 'Z': case 'z':
      noInterrupts(); encCount = 0; interrupts();
      setSetpoint(0.0);
      resetController(0.0);
      printInfo();
      break;
    case 'T': case 't':
      streaming = (cmd[1] != '0');
      break;
    case 'B': case 'b':
      runBreakawayTest();
      break;
    case '?':
      printInfo();
      break;
    default:
      Serial.print(F("E,unknown command: "));
      Serial.println(cmd);
  }
}

void pollSerial() {
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (rxLen > 0) {
        rxBuf[rxLen] = '\0';
        handleCommand(rxBuf);
        rxLen = 0;
      }
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = ch;
    }
  }
}

// ---------------------------------------------------------------------------
void setup() {
  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  setMotor(0);

#if ENC_DECODING == 4
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), isrEncA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), isrEncB, CHANGE);
#else
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), isrEncA, RISING);
#endif

  Serial.begin(115200);
  Serial.println(F("READY,dc_motor_pid,1.0"));
  setSetpoint(0.0);                 // power-up position is 0 deg
  resetController(0.0);
  printInfo();
  nextTick = micros() + TS_US;
}

void loop() {
  pollSerial();
  if ((long)(micros() - nextTick) >= 0) {   // fixed-rate scheduler (wrap-safe)
    nextTick += TS_US;
    controlStep();
  }
}
