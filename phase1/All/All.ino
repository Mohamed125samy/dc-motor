// =========================================================================
// CHANGE THIS MACRO TO SWITCH MODES:
//   1 = Lab 5 Part 1   : Manual PWM & Direction Test (9600 baud)
//   2 = Lab 5 Part 2A  : Encoder Pulse Counter for PPR & CPR (9600 baud)
//   3 = Lab 5 Part 2B  : Steady-State RPM & Serial Plotter (9600 baud)
//   4 = Project Phase 1: 2.5s Step-Response CSV Logger (115200 baud)
// =========================================================================
#define CURRENT_MODE 1

// --- User Constants (Update CPR after finishing Step 2!) ---
const float CPR = 374.0;          // Replace with your measured output-shaft CPR
const unsigned long TS_MS = 10;   // 10 ms sample period for Mode 4 (Simulink)

// --- Pin Definitions (D2 & D3 reserved for Encoder Interrupts) ---
const int enPin   = 6;  // Moved from D3 to D6 (PWM ~) so D3 is free for Encoder B
const int in1Pin  = 4;  // Your original IN1
const int in2Pin  = 5;  // Your original IN2
const int encAPin = 2;  // INT0 -> Encoder A
const int encBPin = 3;  // INT1 -> Encoder B

volatile long pulseCount = 0;

// Interrupt Service Routine: triggers on every rising edge of Encoder A
void countPulse() {
  if (digitalRead(encBPin) == LOW) pulseCount++;
  else                             pulseCount--;
}

// Helper function to drive H-Bridge
void setMotor(int speedInput) {
  speedInput = constrain(speedInput, -255, 255);
  int pwmValue = abs(speedInput);

  if (speedInput > 0) {
    digitalWrite(in1Pin, HIGH);
    digitalWrite(in2Pin, LOW);
  } else if (speedInput < 0) {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, HIGH);
  } else {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, LOW);
  }
  analogWrite(enPin, pwmValue);
}

void setup() {
  pinMode(enPin, OUTPUT);
  pinMode(in1Pin, OUTPUT);
  pinMode(in2Pin, OUTPUT);
  pinMode(encAPin, INPUT_PULLUP);
  pinMode(encBPin, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(encAPin), countPulse, RISING);
  setMotor(0);

#if CURRENT_MODE == 4
  Serial.begin(115200); // High baud rate so 10 ms logging never lags
#else
  Serial.begin(9600);
#endif

#if CURRENT_MODE == 1
  Serial.println("[MODE 1] Enter motor speed (-255 to 255):");
#elif CURRENT_MODE == 2
  Serial.println("[MODE 2] Turn shaft by hand (12V OFF). Send 'r' to reset count to 0.");
#elif CURRENT_MODE == 3
  Serial.println("[MODE 3] Enter PWM (-255 to 255) to plot RPM:");
#elif CURRENT_MODE == 4
  Serial.println("[MODE 4 - 115200 BAUD] Enter step PWM (e.g., 150) to log 2.5s CSV:");
#endif
}

// =========================================================================
// MODE 1: Your Original PWM & Direction Test (Lab 5 Part 1)
// =========================================================================
#if CURRENT_MODE == 1
void loop() {
  if (Serial.available() > 0) {
    int speedInput = Serial.parseInt();
    delay(5);
    while (Serial.available() > 0) Serial.read();

    speedInput = constrain(speedInput, -255, 255);
    setMotor(speedInput);

    if (speedInput > 0)      Serial.print("Direction: Forward | ");
    else if (speedInput < 0) Serial.print("Direction: Reverse | ");
    else                     Serial.print("Direction: Stopped | ");

    Serial.print("Input: ");
    Serial.print(speedInput);
    Serial.print(" | PWM (EN): ");
    Serial.println(abs(speedInput));
  }
}

// =========================================================================
// MODE 2: Manual Pulse Counter for PPR & CPR (Lab 5 Part 2A)
// =========================================================================
#elif CURRENT_MODE == 2
void loop() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == 'r' || cmd == 'R' || cmd == '0') {
      noInterrupts();
      pulseCount = 0;
      interrupts();
      Serial.println("--- Count Reset to 0 ---");
    }
  }

  noInterrupts();
  long c = pulseCount;
  interrupts();

  Serial.print("count = ");
  Serial.println(c);
  delay(100);
}

// =========================================================================
// MODE 3: Live Speed in RPM & Serial Plotter (Lab 5 Part 2B)
// =========================================================================
#elif CURRENT_MODE == 3
int currentPwm = 0;
long lastCount = 0;
unsigned long lastTime = 0;

void loop() {
  if (Serial.available() > 0) {
    currentPwm = constrain(Serial.parseInt(), -255, 255);
    delay(5);
    while (Serial.available() > 0) Serial.read();
    setMotor(currentPwm);
  }

  if (millis() - lastTime >= 100) {
    lastTime += 100;
    noInterrupts();
    long c = pulseCount;
    interrupts();

    long deltaCounts = c - lastCount;
    lastCount = c;
    float rpm = (deltaCounts / CPR) * 600.0; // 100 ms sample -> *600 for RPM

    Serial.print("PWM:");
    Serial.print(currentPwm);
    Serial.print(",RPM:");
    Serial.println(rpm);
  }
}

// =========================================================================
// MODE 4: Phase 1 Step-Response CSV Logger (For Simulink Parameter Estimator)
// =========================================================================
#elif CURRENT_MODE == 4
int stepPwm = 0;
bool isLogging = false;
unsigned long startTime = 0;
unsigned long lastSample = 0;
long prevCounts = 0;

void loop() {
  if (Serial.available() > 0) {
    int cmd = Serial.parseInt();
    delay(5);
    while (Serial.available() > 0) Serial.read();

    if (cmd != 0) {
      noInterrupts();
      pulseCount = 0;
      interrupts();
      prevCounts = 0;
      stepPwm = constrain(cmd, -255, 255);
      startTime = millis();
      lastSample = startTime;
      isLogging = true;

      Serial.println("time_s,pwm,angle_deg,rpm,counts");
      // Log 0.1s (10 samples) at PWM = 0 so Simulink sees the exact step edge
      for (int i = 0; i < 10; i++) {
        Serial.print((millis() - startTime) / 1000.0, 3);
        Serial.println(",0,0.00,0.00,0");
        delay(TS_MS);
      }
      setMotor(stepPwm);
    }
  }

  if (isLogging && (millis() - lastSample >= TS_MS)) {
    lastSample += TS_MS;
    unsigned long elapsed = millis() - startTime;

    noInterrupts();
    long c = pulseCount;
    interrupts();

    long deltaC = c - prevCounts;
    prevCounts = c;

    float angleDeg = (c / CPR) * 360.0;
    float rpm = (deltaC / CPR) * (60000.0 / TS_MS);

    Serial.print(elapsed / 1000.0, 3); Serial.print(",");
    Serial.print(stepPwm);             Serial.print(",");
    Serial.print(angleDeg, 2);         Serial.print(",");
    Serial.print(rpm, 2);              Serial.print(",");
    Serial.println(c);

    if (elapsed >= 2500) { // Stop automatically after 2.5 seconds
      setMotor(0);
      stepPwm = 0;
      isLogging = false;
      Serial.println("--- DONE ---");
    }
  }
}
#endif
