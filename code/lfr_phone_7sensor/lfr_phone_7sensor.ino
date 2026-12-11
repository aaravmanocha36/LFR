#include <Arduino.h>
#include <BluetoothSerial.h>

BluetoothSerial phone;
bool bluetoothReady = false;

// Default to passive voltage readings on the existing wiring. Enable RC timing
// only for a confirmed QTR-8RC with D8 on GPIO21 (GPIO34 is input-only).
constexpr bool USE_QTR_RC = false;
// Robot's left to right, D8 through D1, when facing its direction of travel.
const byte ir[] = {USE_QTR_RC ? 21 : 34, 32, 33, 25, 26, 27, 14};  // D1 (GPIO13, robot right) is cracked and disconnected.
constexpr int SENSOR_COUNT = sizeof(ir) / sizeof(ir[0]);

const byte IR_ENABLE = 22, BOOT_BTN = 0, LED = 2;
const byte A1_PIN = 18, A2_PIN = 19, PWM_A = 5;
const byte B1_PIN = 16, B2_PIN = 17, PWM_B = 4, STBY = 23;

const uint32_t WHITE_MS = 1000, SWEEP_MS = 5000;
const int MIN_CONTRAST = 150;
const int TEST_PWM = 150, MAX_PWM = 170;

float kp = 65, ki = 0, kd = 0.30f;
int base = 50;

enum Mode { CALIBRATE, MOTOR_CHECK, IDLE, TRACK };
Mode mode = CALIBRATE;
int lowIR[SENSOR_COUNT], highIR[SENSOR_COUNT], whiteMin[SENSOR_COUNT], whiteMax[SENSOR_COUNT];
int whiteIR[SENSOR_COUNT], blackIR[SENSOR_COUNT], smoothIR[SENSOR_COUNT];
bool firstCalibrationSample, sweeping;
uint32_t lastSample;
bool calibrated = false, pwmOK = false, haveError = false;
uint32_t since, lastTick, lastSeen;
const uint32_t CONTROL_US = USE_QTR_RC ? 5000 : 2000;
const uint32_t SEARCH_MS = 450;
const int SEARCH_PWM = 65;
int lastSide = 0;
float previousError = 0, integral = 0, filteredD = 0;

void readSensors(int raw[SENSOR_COUNT]) {
  if (!USE_QTR_RC) {
    for (int i = 0; i < SENSOR_COUNT; ++i) raw[i] = analogRead(ir[i]);
    return;
  }

  constexpr uint32_t timeoutUs = 3000;
  for (byte pin : ir) {
    pinMode(pin, INPUT);
    digitalWrite(pin, HIGH);  // Preload the output latch while high-impedance.
    pinMode(pin, OUTPUT);
  }
  delayMicroseconds(10);

  uint32_t releasedAt[SENSOR_COUNT];
  for (int i = 0; i < SENSOR_COUNT; ++i) {
    raw[i] = -1;
    pinMode(ir[i], INPUT);
    releasedAt[i] = micros();
  }

  int remaining = SENSOR_COUNT;
  while (remaining > 0) {
    for (int i = 0; i < SENSOR_COUNT; ++i) {
      if (raw[i] >= 0) continue;
      uint32_t elapsed = micros() - releasedAt[i];
      if (elapsed >= timeoutUs || digitalRead(ir[i]) == LOW) {
        raw[i] = min(elapsed, timeoutUs);
        --remaining;
      }
    }
  }
}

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
  calibrated = false;
  stopRobot();
  firstCalibrationSample = true;
  sweeping = false;
  since = millis();
  lastSample = since - 2;
  mode = CALIBRATE;
  Serial.println("Keep D8 through D2 over plain WHITE at driving height for 1 second.");
}

void calibrateStep() {
  uint32_t now = millis();
  if (now - lastSample < 2) return;
  lastSample = now;
  if (!sweeping && now - since >= WHITE_MS && !firstCalibrationSample) {
    sweeping = true;
    since = now;
    Serial.println("Now sweep the tape under D8 through D2 for 5 seconds at the same height.");
  }

  int raw[SENSOR_COUNT];
  readSensors(raw);
  for (int i = 0; i < SENSOR_COUNT; i++) {
    // Smooth calibration samples so a single spike cannot set an endpoint.
    if (firstCalibrationSample) {
      smoothIR[i] = whiteMin[i] = whiteMax[i] = raw[i];
      lowIR[i] = highIR[i] = raw[i];
    } else {
      smoothIR[i] = (3 * smoothIR[i] + raw[i] + 2) / 4;
    }
    if (!sweeping) {
      whiteMin[i] = min(whiteMin[i], smoothIR[i]);
      whiteMax[i] = max(whiteMax[i], smoothIR[i]);
    }
    lowIR[i] = min(lowIR[i], smoothIR[i]);
    highIR[i] = max(highIR[i], smoothIR[i]);
  }
  firstCalibrationSample = false;
  digitalWrite(LED, (now / 150) % 2);
  if (!sweeping || now - since < SWEEP_MS) return;

  calibrated = true;
  for (int i = 0; i < SENSOR_COUNT; i++) {
    int rise = highIR[i] - whiteMax[i];
    int fall = whiteMin[i] - lowIR[i];
    bool blackIsHigher = rise > fall;
    whiteIR[i] = blackIsHigher ? whiteMax[i] : whiteMin[i];
    blackIR[i] = blackIsHigher ? highIR[i] : lowIR[i];
    int contrast = abs(blackIR[i] - whiteIR[i]);
    int noise = whiteMax[i] - whiteMin[i];
    int required = max(MIN_CONTRAST, noise * 2);
    Serial.printf("D%d white=%d..%d tapeEstimate=%d span=%d required=%d",
                  8 - i, whiteMin[i], whiteMax[i], blackIR[i], contrast, required);
    if (contrast >= required) Serial.println(" OK");
    else {
      Serial.println(contrast < MIN_CONTRAST ? " LOW SURFACE CHANGE" : " WHITE VARIED TOO MUCH");
      calibrated = false;
    }
  }

  if (!calibrated) {
    stopRobot();
    Serial.println("Calibration stopped. Send raw on white and again on tape, or send cal to retry.");
    return;
  }

  digitalWrite(LED, HIGH);
  drive(TEST_PWM, TEST_PWM);
  since = millis();
  mode = MOTOR_CHECK;
  Serial.println("Both motors forward for 5 seconds.");
}

// Line position: -1 = left edge, 0 = center, +1 = right edge.
bool lineError(float &error, bool report = false) {
  int raw[SENSOR_COUNT];
  readSensors(raw);
  int total = 0, weighted = 0, peak = 0;
  if (report) Serial.print("Black strength D8..D2 (D1 off):");
  for (int i = 0; i < SENSOR_COUNT; i++) {
    int span = blackIR[i] - whiteIR[i];  // Signed: each channel learns its own polarity.
    int v = constrain((raw[i] - whiteIR[i]) * 1000 / span, 0, 1000);
    if (report) Serial.printf(" %d", v);
    if (v < 100) continue;
    total += v;
    weighted += v * (2 * i - 7);
    peak = max(peak, v);
  }
  if (peak < 250) {
    if (report) Serial.println("  NO LINE");
    return false;
  }
  error = weighted / (7.0f * total);
  if (report) Serial.printf("  %s %.2f\n", error < -0.15f ? "LEFT" : error > 0.15f ? "RIGHT" : "CENTER", error);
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
  lastSide = previousError > 0.15f ? 1 : previousError < -0.15f ? -1 : 0;
  lastSeen = millis();
  lastTick = micros();
  mode = TRACK;
}

void trackStep() {
  uint32_t now = micros(), elapsed = now - lastTick;
  if (elapsed < CONTROL_US) return;
  lastTick = now;
  float dt = min(elapsed, (uint32_t)50000) * 0.000001f;
  float error;

  if (!lineError(error)) {
    haveError = false;
    integral = filteredD = 0;
    if (millis() - lastSeen >= SEARCH_MS) {
      stopRobot();
      Serial.println("Line lost. Recenter and press BOOT or send go.");
    } else if (lastSide == 0) {
      // Line disappeared from the center. Hold still while looking for it.
      digitalWrite(STBY, LOW);
    } else {
      // Turn in place toward the last sighting while continuing to sample.
      drive(lastSide * SEARCH_PWM, -lastSide * SEARCH_PWM);
    }
    return;
  }

  lastSide = error > 0.15f ? 1 : error < -0.15f ? -1 : 0;
  lastSeen = millis();
  float slope = haveError ? (error - previousError) / dt : 0;
  filteredD += (dt / (0.025f + dt)) * (slope - filteredD);
  integral = constrain(integral + ki * error * dt, -25.0f, 25.0f);
  int turn = lroundf(kp * error + integral + kd * filteredD);
  int speed = lroundf(base * (1.0f - 0.65f * fabsf(error)));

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
  if (!strcmp(s, "cal") && mode == IDLE) { beginCalibration(); return; }
  if (!strcmp(s, "raw") && mode == IDLE) {
    int readings[SENSOR_COUNT];
    readSensors(readings);
    Serial.print(USE_QTR_RC ? "RC time (us)" : "Analog (ADC counts)");
    for (int i = 0; i < SENSOR_COUNT; ++i) Serial.printf(" D%d=%d", 8 - i, readings[i]);
    Serial.println();
    return;
  }
  if (!strcmp(s, "check") && mode == IDLE) {
    if (calibrated) {
      float position;
      lineError(position, true);
    } else {
      Serial.println("Calibrate first: place on white and send cal.");
    }
    return;
  }
  if (!strcmp(s, "go")) { startTracking(); return; }

  if (mode != TRACK && mode != IDLE) return;
  char key[8], extra;
  float v;
  if (sscanf(s, "%7s %f %c", key, &v, &extra) != 2 || !isfinite(v)) return;
  if (!strcmp(key, "kp")) kp = constrain(v, 0.0f, 250.0f);
  else if (!strcmp(key, "ki")) {
    ki = constrain(v, 0.0f, 100.0f);
    integral = 0;
  }
  else if (!strcmp(key, "kd")) kd = constrain(v, 0.0f, 10.0f);
  else if (!strcmp(key, "base")) base = (int)constrain(v, 0.0f, 150.0f);
  else return;
  Serial.printf("kp=%.2f ki=%.2f kd=%.2f base=%d\n", kp, ki, kd, base);
}

void serialStep() {
  static char buf[32];
  static size_t n = 0;
  for (int i = 0; i < 32 && Serial.available(); ++i) {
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
    if (connected && (mode == TRACK || mode == MOTOR_CHECK)) stopRobot();
    connected = false;
    selector = 0;
    for (int i = 0; i < 32 && phone.available(); ++i) phone.read();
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
    if (mode != TRACK) Serial.printf("Phone: kp=%.3f ki=%.5f kd=%.3f base=%d\n", kp, ki, kd, base);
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
    Serial.println("Motor check done. Send check with wheels stopped. Place on line, then tap BOOT or send go.");
  } else if (mode == TRACK) {
    trackStep();
  }
}
