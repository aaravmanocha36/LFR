#include <Arduino.h>
#include <BluetoothSerial.h>

BluetoothSerial phone;
bool bluetoothReady = false;

// D1 to D8 in physical left-to-right order
const byte ir[] = {34, 32, 33, 25, 26, 27, 14, 13};
const byte IR_ENABLE = 22, BOOT_BTN = 0, LED = 2;
const byte A1_PIN = 18, A2_PIN = 19, PWM_A = 5;
const byte B1_PIN = 16, B2_PIN = 17, PWM_B = 4, STBY = 23;

const bool BLACK_READS_HIGH = true;
const int TEST_PWM = 150, MAX_PWM = 170;

float kp = 65, ki = 0, kd = 0.30f;
int base = 50;

enum Mode { CALIBRATE, MOTOR_CHECK, IDLE, TRACK };
Mode mode = CALIBRATE;
int lowIR[8], highIR[8];
bool calibrated = false, pwmOK = false, haveError = false;
uint32_t since, lastTick, lastSeen;
float previousError = 0, integral = 0, filteredD = 0;

void motor(byte in1, byte in2, byte pwm, int value) {
  value = constrain(value, -MAX_PWM, MAX_PWM);
  digitalWrite(in1, value >= 0);
  digitalWrite(in2, value < 0);
  ledcWrite(pwm, abs(value));
}

void drive(int left, int right) {
  motor(A1_PIN, A2_PIN, PWM_A, left);
  motor(B1_PIN, B2_PIN, PWM_B, right);
  digitalWrite(STBY, HIGH);
}

void stopRobot() {
  digitalWrite(STBY, LOW);
  mode = IDLE;
  digitalWrite(LED, calibrated);
}

void beginCalibration() {
  stopRobot();
  calibrated = false;
  for (int i = 0; i < 8; i++) {
    lowIR[i] = 4095;
    highIR[i] = 0;
  }
  since = millis();
  mode = CALIBRATE;
  Serial.println("Sweep all 8 sensors across black and white for 5 seconds.");
}

void calibrateStep() {
  for (int i = 0; i < 8; i++) {
    int raw = analogRead(ir[i]);
    lowIR[i] = min(lowIR[i], raw);
    highIR[i] = max(highIR[i], raw);
  }
  digitalWrite(LED, (millis() / 150) % 2);
  if (millis() - since < 5000) return;

  calibrated = true;
  for (int i = 0; i < 8; i++) {
    if (highIR[i] - lowIR[i] < 150) {
      Serial.printf("Weak contrast on D%d\n", i + 1);
      calibrated = false;
    }
  }

  if (!calibrated) {
    stopRobot();
    Serial.println("Check sensor wiring/height, then send cal.");
    return;
  }

  stopRobot();
  Serial.println("Ready. Place tape, then send check. Wheels stopped.");
}

// Line position: -1 = left edge, 0 = center, +1 = right edge.
bool lineError(float &error) {
  int total = 0, weighted = 0, peak = 0;
  for (int i = 0; i < 8; i++) {
    int raw = analogRead(ir[i]);
    int v = constrain((raw - lowIR[i]) * 1000 / (highIR[i] - lowIR[i]),
                      0, 1000);
    if (!BLACK_READS_HIGH) v = 1000 - v;
    if (v < 100) continue;
    total += v;
    weighted += v * (2 * i - 7);
    peak = max(peak, v);
  }
  if (peak < 250) return false;
  error = weighted / (7.0f * total);
  return true;
}

void startTracking() {
  if (!calibrated || !pwmOK || mode != IDLE) return;
  if (!lineError(previousError)) {
    Serial.println("Place the sensor over the line and press BOOT again.");
    return;
  }
  integral = filteredD = 0;
  haveError = false;
  lastSeen = millis();
  lastTick = micros();
  mode = TRACK;
}

void trackStep() {
  uint32_t now = micros(), elapsed = now - lastTick;
  if (elapsed < 5000) return;  // Aim for one update every 5 ms
  lastTick = now;
  float dt = min(elapsed, (uint32_t)50000) * 0.000001f;
  float error;

  if (!lineError(error)) {
    haveError = false;
    integral = filteredD = 0;
    if (millis() - lastSeen >= 250) {
      stopRobot();
      Serial.println("Line lost. Recenter and press BOOT.");
    } else if (previousError >= 0) {
      drive(65, 0);
    } else {
      drive(0, 65);
    }
    return;
  }

  lastSeen = millis();
  float slope = haveError ? (error - previousError) / dt : 0;
  filteredD += (dt / (0.025f + dt)) * (slope - filteredD);
  integral = constrain(integral + ki * error * dt, -25.0f, 25.0f);
  int turn = lroundf(kp * error + integral + kd * filteredD);
  int speed = lroundf(base * (1.0f - 0.30f * fabsf(error)));

  drive(speed + turn, speed - turn);
  previousError = error;
  haveError = true;
}

void buttonStep() {
  static bool previous = HIGH, stable = HIGH;
  static uint32_t changed = 0;
  bool raw = digitalRead(BOOT_BTN);
  if (raw != previous) {
    previous = raw;
    changed = millis();
  }
  if (raw == stable || millis() - changed < 30) return;
  stable = raw;
  if (stable == LOW) {
    if (mode == IDLE) startTracking();
    else stopRobot();
  }
}

void command(const char *s) {
  if (!strcmp(s, "stop")) { stopRobot(); return; }
  if (mode != IDLE) return;
  if (!strcmp(s, "cal")) { beginCalibration(); return; }
  if (!strcmp(s, "check")) {
    if (!calibrated) {
      Serial.println("Calibration incomplete. Send cal and sweep the tape.");
      return;
    }
    float error;
    if (!lineError(error)) {
      Serial.println("LOST");
      return;
    }
    const char *side = fabsf(error) < 0.15f ? "CENTER" : (error < 0 ? "LEFT" : "RIGHT");
    Serial.printf("%s  position=%.2f\n", side, error);
    return;
  }
  if (!strcmp(s, "go")) { startTracking(); return; }

  char key[8], extra;
  float v;
  if (sscanf(s, "%7s %f %c", key, &v, &extra) != 2 || !isfinite(v)) return;
  if (!strcmp(key, "kp")) kp = constrain(v, 0.0f, 250.0f);
  else if (!strcmp(key, "ki")) ki = constrain(v, 0.0f, 100.0f);
  else if (!strcmp(key, "kd")) kd = constrain(v, 0.0f, 10.0f);
  else if (!strcmp(key, "base")) base = (int)constrain(v, 0.0f, 150.0f);
  else return;
  Serial.printf("kp=%.2f ki=%.2f kd=%.2f base=%d\n", kp, ki, kd, base);
}

void serialStep() {
  static char buf[32];
  static size_t n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (n < sizeof(buf)) {
        buf[n] = 0;
        command(buf);
      }
      n = 0;
    } else if (n < sizeof(buf)) {
      buf[n++] = c;
    }
  }
}

// Hackster PID controller sends a selector byte followed by its value.
void phoneStep() {
  static uint8_t selector = 0;
  static uint8_t numerator[] = {65, 0, 3};
  static uint8_t decimals[] = {0, 0, 1};
  static bool connected = false;
  if (!bluetoothReady) return;
  if (!phone.hasClient()) {
    if (connected && mode == TRACK) stopRobot();
    connected = false;
    selector = 0;
    return;
  }
  connected = true;
  for (int i = 0; i < 32 && phone.available(); ++i) {
    int incoming = phone.read();
    if (incoming < 0) break;
    if (selector == 0) {
      if (incoming >= 1 && incoming <= 7) selector = incoming;
      continue;
    }
    uint8_t key = selector;
    selector = 0;
    if (key == 7) {
      if (incoming == 0) stopRobot();
      if (incoming == 1) startTracking();
      continue;
    }
    int axis = (key - 1) / 2;
    if (key % 2) numerator[axis] = incoming;
    else if (incoming <= 5) decimals[axis] = incoming;
    else continue;
    const float scale[] = {1, 10, 100, 1000, 10000, 100000};
    float gain = numerator[axis] / scale[decimals[axis]];
    if (axis == 0) kp = min(gain, 250.0f);
    if (axis == 1) {
      ki = min(gain, 100.0f);
      integral = 0;
    }
    if (axis == 2) kd = min(gain, 10.0f);
    Serial.printf("Phone: kp=%.3f ki=%.5f kd=%.3f base=%d\n", kp, ki, kd, base);
  }
}

void setup() {
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);
  Serial.begin(115200);
  for (byte p : {A1_PIN, A2_PIN, B1_PIN, B2_PIN, LED, IR_ENABLE}) {
    pinMode(p, OUTPUT);
  }
  pinMode(BOOT_BTN, INPUT_PULLUP);
  digitalWrite(IR_ENABLE, HIGH);
  analogReadResolution(12);

  pwmOK = ledcAttach(PWM_A, 20000, 8) && ledcAttach(PWM_B, 20000, 8);
  if (!pwmOK) {
    stopRobot();
    Serial.println("PWM setup failed.");
    return;
  }
  bluetoothReady = phone.begin("LFR-PID");
  if (!bluetoothReady) Serial.println("Bluetooth unavailable. USB tuning is ready.");
  beginCalibration();
}

void loop() {
  if (!pwmOK) return;
  buttonStep();
  serialStep();
  phoneStep();

  if (mode == CALIBRATE) {
    calibrateStep();
  } else if (mode == MOTOR_CHECK && millis() - since >= 5000) {
    stopRobot();
    Serial.println("Motor check done. Place on line and tap BOOT.");
  } else if (mode == TRACK) {
    trackStep();
  }
}