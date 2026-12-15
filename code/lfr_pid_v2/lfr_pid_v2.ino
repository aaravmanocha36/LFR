// LFR PID code v2
// ESP32 + analog IR sensor array (8 sensors) + TB6612FNG + 2S lipo
// pins are the same as LFR_Parts_and_Connections.pdf, except sensor D8 is on D34
// because D21 cant read analog
//
// how to use:
// 1. turn on, LED blinks for 5 sec -> sweep the sensor over the black line and white
// 2. if calibration worked both wheels spin forward for 2 sec (hold the robot up!)
//    then LED stays on. put robot on the line and press BOOT to start
// 3. press BOOT again to stop
// if LED is off after calibrating, it didnt see black and white properly.
// press BOOT to calibrate again.
//
// commands (USB serial 115200 or bluetooth "LFR-PID" when TUNING_MODE is 1):
// kp 65, ki 0, kd 0.3, base 90, go, stop, cal, show, raw

#include <Arduino.h>
#include <stdarg.h>

// 1 = bluetooth on so i can tune from my phone
// 0 = radios off, use this for the competition
#define TUNING_MODE 1

#if TUNING_MODE
#include <BluetoothSerial.h>
BluetoothSerial bt;
#endif

// sensor pins D1 to D8 (on my robot D1 is on the RIGHT side, see REVERSE_SENSORS)
// all of these have to be ADC pins
const uint8_t SENSOR[8] = {13, 14, 27, 26, 25, 33, 32, 34};
const uint8_t IR_LED = 22;  // sensor IR (LEDON) pin

// TB6612FNG
const uint8_t AIN1 = 18, AIN2 = 19, PWMA = 5;  // left motor
const uint8_t BIN1 = 16, BIN2 = 17, PWMB = 4;  // right motor (16 = RX2, 17 = TX2)
const uint8_t STBY = 23;

const uint8_t LED = 2;
const uint8_t BOOT_BTN = 0;

// change these if something goes the wrong way
const bool BLACK_READS_HIGH = true;      // if line reads as white, make this false
const bool REVERSE_SENSORS = true;        // true = D1 on robot's right. robot steers away from line -> flip this
const bool LEFT_MOTOR_REVERSED = false;   // motor spins backwards -> make this true
const bool RIGHT_MOTOR_REVERSED = false;

// set a sensor to false if its broken, then it gets ignored (D1 ... D8)
const bool SENSOR_ON[8] = {true, true, true, true, true, true, true, true};

const int MAX_DUTY = 200;             // out of 255, keeps N20 motors around 6.6V on a full 2S
const uint16_t MIN_RANGE = 150;       // ADC counts, less than this = sensor didnt see black and white
const uint32_t CAL_TIME = 5000;       // ms
const uint32_t TEST_TIME = 2000;      // ms, wheel spin after calibration
const int TEST_SPEED = 120;
const uint32_t LOOP_US = 2000;        // PID runs every 2 ms
const uint32_t LOST_TIMEOUT = 1000;   // ms, stop if the line is gone this long
const int SEARCH_SPEED = 90;          // turning speed when the line is lost

float kp = 65, ki = 0, kd = 0.3;
int base = 90;

enum Mode { CALIBRATING, MOTOR_TEST, IDLE, RUNNING };
Mode mode = IDLE;
bool calibrated = false;
bool pwmOK = false;

uint16_t raw[8];
uint16_t calMin[8], calMax[8];
int value[8];  // 0 = white, 1000 = black

float lastError = 0, integral = 0, dFiltered = 0;
bool firstStep = true;
uint32_t calStart = 0, testStart = 0, lastTime = 0, lastSeen = 0;

// prints to USB and to the phone
void say(const char *fmt, ...) {
  char msg[100];
  va_list args;
  va_start(args, fmt);
  vsnprintf(msg, sizeof(msg), fmt, args);
  va_end(args);
  Serial.println(msg);
#if TUNING_MODE
  if (bt.hasClient()) bt.println(msg);
#endif
}

// ---------- motors ----------

void setMotor(uint8_t in1, uint8_t in2, uint8_t pwm, int speed, bool reversed) {
  if (reversed) speed = -speed;
  speed = constrain(speed, -MAX_DUTY, MAX_DUTY);
  digitalWrite(in1, speed > 0 ? HIGH : LOW);
  digitalWrite(in2, speed < 0 ? HIGH : LOW);
  ledcWrite(pwm, abs(speed));
}

void drive(int left, int right) {
  setMotor(AIN1, AIN2, PWMA, left, LEFT_MOTOR_REVERSED);
  setMotor(BIN1, BIN2, PWMB, right, RIGHT_MOTOR_REVERSED);
  digitalWrite(STBY, HIGH);
}

void stopMotors() {
  digitalWrite(STBY, LOW);
  setMotor(AIN1, AIN2, PWMA, 0, false);
  setMotor(BIN1, BIN2, PWMB, 0, false);
}

void stopRobot() {
  stopMotors();
  mode = IDLE;
  digitalWrite(LED, calibrated ? HIGH : LOW);
}

// ---------- sensor ----------

// reads all 8 sensors (0-4095) and turns them into 0 = white, 1000 = black
void readSensors() {
  for (int i = 0; i < 8; i++) raw[i] = analogRead(SENSOR[i]);

  for (int i = 0; i < 8; i++) {
    if (calMax[i] > calMin[i]) {
      long v = ((long)raw[i] - calMin[i]) * 1000L / (calMax[i] - calMin[i]);
      v = constrain(v, 0L, 1000L);
      value[i] = BLACK_READS_HIGH ? v : 1000 - v;
    } else {
      value[i] = 0;
    }
  }
}

// error: -1 = line on the left side, 0 = middle, +1 = line on the right side
// returns false if no sensor sees the line
bool readLine(float &error) {
  readSensors();
  long sum = 0, weighted = 0;
  int peak = 0;
  for (int i = 0; i < 8; i++) {
    if (!SENSOR_ON[i]) continue;
    int v = value[i];
    if (v < 50) continue;  // ignore noise
    int pos = REVERSE_SENSORS ? 7 - i : i;
    sum += v;
    weighted += (long)v * pos * 1000;
    if (v > peak) peak = v;
  }
  if (peak < 300) return false;
  error = ((float)weighted / sum - 3500.0f) / 3500.0f;
  return true;
}

// ---------- calibration ----------

void startCalibration() {
  stopMotors();
  calibrated = false;
  for (int i = 0; i < 8; i++) {
    calMin[i] = 4095;
    calMax[i] = 0;
  }
  calStart = millis();
  mode = CALIBRATING;
  say("calibrating, sweep the sensor over black and white for 5 sec");
}

void calibrationStep() {
  readSensors();
  for (int i = 0; i < 8; i++) {
    if (raw[i] < calMin[i]) calMin[i] = raw[i];
    if (raw[i] > calMax[i]) calMax[i] = raw[i];
  }
  digitalWrite(LED, (millis() / 150) % 2);

  if (millis() - calStart < CAL_TIME) return;

  calibrated = true;
  for (int i = 0; i < 8; i++) {
    if (SENSOR_ON[i] && calMax[i] - calMin[i] < MIN_RANGE) {
      say("D%d didnt see black and white (min %u max %u)", i + 1, calMin[i], calMax[i]);
      calibrated = false;
    }
  }
  if (!calibrated) {
    stopRobot();
    say("calibration failed, check sensor height/wiring and press BOOT to try again");
    return;
  }
  say("calibration done, spinning both wheels for 2 sec");
  digitalWrite(LED, HIGH);
  drive(TEST_SPEED, TEST_SPEED);
  testStart = millis();
  mode = MOTOR_TEST;
}

void motorTestStep() {
  if (millis() - testStart < TEST_TIME) return;
  stopRobot();
  say("ready, put it on the line and press BOOT");
}

// ---------- PID ----------

void startRun() {
  if (mode != IDLE || !calibrated) return;
  float error;
  if (!readLine(error)) {
    say("cant see the line, put the sensor on it and try again");
    return;
  }
  lastError = error;
  integral = 0;
  dFiltered = 0;
  firstStep = true;
  lastSeen = millis();
  lastTime = micros();
  mode = RUNNING;
  digitalWrite(LED, HIGH);
  say("go!");
}

void runStep() {
  uint32_t now = micros();
  if (now - lastTime < LOOP_US) return;
  float dt = (now - lastTime) / 1000000.0f;
  lastTime = now;
  if (dt > 0.05f) dt = 0.05f;
  if (dt < 0.0001f) dt = 0.0001f;

  float error;
  if (!readLine(error)) {
    // line lost: turn towards the side it was last seen
    integral = 0;
    dFiltered = 0;
    firstStep = true;
    if (millis() - lastSeen > LOST_TIMEOUT) {
      stopRobot();
      say("line lost, stopped. press BOOT to start again");
      return;
    }
    if (lastError > 0.2f) drive(SEARCH_SPEED, -SEARCH_SPEED);
    else if (lastError < -0.2f) drive(-SEARCH_SPEED, SEARCH_SPEED);
    else drive(base, base);  // probably a gap in a straight line
    return;
  }
  lastSeen = millis();

  float d = firstStep ? 0 : (error - lastError) / dt;
  dFiltered += (d - dFiltered) * (dt / (0.02f + dt));  // small filter so D isnt too noisy
  integral += ki * error * dt;
  integral = constrain(integral, -50.0f, 50.0f);

  float turn = kp * error + integral + kd * dFiltered;
  float speed = base * (1.0f - 0.3f * fabsf(error));  // slow down a bit on curves

  drive(lroundf(speed + turn), lroundf(speed - turn));

  lastError = error;
  firstStep = false;
}

// ---------- button ----------

void buttonStep() {
  static bool lastRaw = HIGH, stable = HIGH;
  static uint32_t changedAt = 0;
  bool r = digitalRead(BOOT_BTN);
  if (r != lastRaw) {
    lastRaw = r;
    changedAt = millis();
  }
  if (r == stable || millis() - changedAt < 30) return;
  stable = r;
  if (stable != LOW) return;  // only act on press

  if (mode == RUNNING || mode == MOTOR_TEST) stopRobot();
  else if (mode == IDLE && calibrated) startRun();
  else if (mode == IDLE) startCalibration();
}

// ---------- commands ----------

void showSettings() {
  say("kp=%.2f ki=%.2f kd=%.3f base=%d", kp, ki, kd, base);
}

void handleCommand(char *s) {
  for (char *p = s; *p; p++) *p = tolower(*p);

  if (!strcmp(s, "stop")) { stopRobot(); return; }
  if (!strcmp(s, "go")) { startRun(); return; }
  if (!strcmp(s, "show")) { showSettings(); return; }
  if (!strcmp(s, "cal")) {
    if (mode == IDLE) startCalibration();
    return;
  }
  if (!strcmp(s, "raw")) {
    if (mode != IDLE) return;
    readSensors();
    say("D1-D8: %d %d %d %d %d %d %d %d", value[0], value[1], value[2], value[3],
        value[4], value[5], value[6], value[7]);
    return;
  }

  char key[8], extra;
  float v;
  if (sscanf(s, "%7s %f %c", key, &v, &extra) != 2 || !isfinite(v)) {
    say("unknown command: %s", s);
    return;
  }
  if (!strcmp(key, "kp")) kp = constrain(v, 0.0f, 300.0f);
  else if (!strcmp(key, "ki")) ki = constrain(v, 0.0f, 100.0f);
  else if (!strcmp(key, "kd")) kd = constrain(v, 0.0f, 10.0f);
  else if (!strcmp(key, "base")) base = (int)constrain(v, 0.0f, (float)MAX_DUTY);
  else {
    say("unknown command: %s", s);
    return;
  }
  showSettings();
}

// reads one line at a time, works with \n or \r\n
void readCommands(Stream &in, char *buf, uint8_t &n) {
  while (in.available()) {
    char c = in.read();
    if (c == '\r' || c == '\n') {
      if (n > 0 && n < 32) {
        buf[n] = 0;
        handleCommand(buf);
      }
      n = 0;
    } else if (n < 31) {
      buf[n++] = c;
    } else {
      n = 32;  // too long, ignore this line
    }
  }
}

// ---------- main ----------

void setup() {
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);  // motors off first thing

  Serial.begin(115200);

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(LED, OUTPUT);
  pinMode(IR_LED, OUTPUT);
  pinMode(BOOT_BTN, INPUT_PULLUP);
  digitalWrite(IR_LED, HIGH);  // IR emitters on
  analogReadResolution(12);

  pwmOK = ledcAttach(PWMA, 20000, 8) && ledcAttach(PWMB, 20000, 8);
  if (!pwmOK) {
    Serial.println("PWM setup failed");
    return;
  }
  stopMotors();

#if TUNING_MODE
  if (!bt.begin("LFR-PID")) Serial.println("bluetooth failed to start");
#endif

  startCalibration();
}

void loop() {
  if (!pwmOK) return;

  static char usbBuf[32];
  static uint8_t usbLen = 0;
  readCommands(Serial, usbBuf, usbLen);
#if TUNING_MODE
  static char btBuf[32];
  static uint8_t btLen = 0;
  readCommands(bt, btBuf, btLen);
#endif

  buttonStep();

  if (mode == CALIBRATING) calibrationStep();
  else if (mode == MOTOR_TEST) motorTestStep();
  else if (mode == RUNNING) runStep();
}
