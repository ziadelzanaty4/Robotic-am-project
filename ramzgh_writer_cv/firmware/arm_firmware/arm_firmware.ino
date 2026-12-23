/*
  arm_firmware.ino - 6-channel PCA9685 serial firmware for ramzgh_writer.

  Wiring (Arduino Uno/Nano):
    PCA9685 VCC -> 5V, GND -> GND, SDA -> A4, SCL -> A5
    External servo power supply -> PCA9685 V+ (common GND with Arduino)
  Channels:
    0 = servo 1 (gripper: joint_gear1)
    1 = servo 2 (wrist pitch: joint5)
    2 = servo 3 (wrist roll:  joint4)
    3 = servo 4 (elbow:       joint3)
    4 = servo 5 (shoulder:    joint2)
    5 = servo 6 (base yaw:    joint1)

  Serial: 115200 baud, newline-terminated.
  All driver commands carry an optional XOR checksum suffix "*XX" (uppercase hex).
  Commands:
    PING                 -> OK PONG
    SCAN                 -> OK <i2c hex addrs>
    E                    -> enable PWM and move all servos to homeDeg (all 0.0 deg)
    D                    -> disable PWM (all channels off)
    S                    -> stop / hold current position
    J <idx> <deci_deg>   -> move single servo index 0..5 to deci_deg / 10.0 deg
    M <d0> <d1> <d2> <d3> <d4> <d5> -> move all 6 servos (deci_deg / 10.0 deg)
    U <ch> <us>          -> raw pulse test in microseconds (calibration only)

  Requires library: "Adafruit PWM Servo Driver Library".
*/
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <stdlib.h>
#include <string.h>

static const uint8_t PCA_ADDR = 0x40;
static const uint8_t NUM_SERVOS = 6;
static const uint16_t ABS_MIN_US = 450;
static const uint16_t ABS_MAX_US = 2550;
static const unsigned long RAMP_INTERVAL_MS = 5;    // fast loop for immediate servo response
static const float MAX_SLEW_DEG_PER_SEC = 1000.0f;  // maximum servo speed (hardware-limited)
static const int DEADBAND_US = 2;                   // skip tiny writes to reduce PCA9685 jitter

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA_ADDR);

struct ServoCal {
  float zeroUs;    // pulse (us) corresponding to 0.0 deg in URDF
  float usPerDeg;  // sign must match URDF positive rotation direction (~11.11 for 180 deg / 500..2500 us)
  float minDeg;    // safe lower limit (deg)
  float maxDeg;    // safe upper limit (deg)
  float homeDeg;   // startup / enable position (deg) - all 0.0
};

// Calibrate zeroUs / usPerDeg per servo with `U <ch> <us>` before attaching links.
// Note: joint1,2,4,5 URDF limits are [-90, +90] deg; joint3 is [0, +180] deg; gripper is [-15.8, +40.1] deg.
// Gripper (ch 0): matches servo_calibration.yaml (0 deg = open, positive = close).
// Reduced maxDeg from 60/90 deg to 40 deg so it does not close too hard or stall.
ServoCal CAL[NUM_SERVOS] = {
  // zeroUs,  usPerDeg,  minDeg,  maxDeg,  homeDeg
  {   500.0f,  11.11f,     0.0f,   40.0f,   0.0f },  // ch 0: servo 1 (joint_gear1 - gripper, open at 0 deg)
  {  1500.0f, -11.11f,   -90.0f,   90.0f,   0.0f },  // ch 1: servo 2 (joint5) - inverted to match URDF
  {  1500.0f,  11.11f,   -90.0f,   90.0f,   0.0f },  // ch 2: servo 3 (joint4)
  {   500.0f,  11.11f,     0.0f,  180.0f,   0.0f },  // ch 3: servo 4 (joint3)
  {  1500.0f, -11.11f,   -90.0f,   90.0f,   0.0f },  // ch 4: servo 5 (joint2) - inverted to match URDF
  {  1500.0f,  11.11f,   -90.0f,   90.0f,   0.0f },  // ch 5: servo 6 (joint1 - base)
};

bool boardOk = false;
bool pwmEnabled = false;
float curDeg[NUM_SERVOS] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
float tgtDeg[NUM_SERVOS] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
uint16_t lastUs[NUM_SERVOS] = {0, 0, 0, 0, 0, 0};
unsigned long lastRampMs = 0;
char rxBuf[96];
uint8_t rxLen = 0;

uint16_t degToUs(uint8_t i, float deg) {
  deg = constrain(deg, CAL[i].minDeg, CAL[i].maxDeg);
  float us = CAL[i].zeroUs + deg * CAL[i].usPerDeg;
  return (uint16_t)constrain(us, (float)ABS_MIN_US, (float)ABS_MAX_US);
}

void writeServoDeg(uint8_t i, float deg, bool force) {
  if (!boardOk || i >= NUM_SERVOS) return;
  deg = constrain(deg, CAL[i].minDeg, CAL[i].maxDeg);
  curDeg[i] = deg;
  uint16_t us = degToUs(i, deg);
  if (force || lastUs[i] == 0 || abs((int)us - (int)lastUs[i]) >= DEADBAND_US) {
    lastUs[i] = us;
    pwm.writeMicroseconds(i, us);
  }
}

void updateRamp() {
  if (!boardOk || !pwmEnabled) return;
  unsigned long now = millis();
  if (now - lastRampMs < RAMP_INTERVAL_MS) return;
  float dt = (now - lastRampMs) * 0.001f;
  if (dt > 0.05f) dt = 0.05f;
  lastRampMs = now;
  float maxStep = MAX_SLEW_DEG_PER_SEC * dt;
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    float err = tgtDeg[i] - curDeg[i];
    if (err > maxStep) {
      writeServoDeg(i, curDeg[i] + maxStep, false);
    } else if (err < -maxStep) {
      writeServoDeg(i, curDeg[i] - maxStep, false);
    } else if (err != 0.0f) {
      writeServoDeg(i, tgtDeg[i], false);
    }
  }
}

void disableAllPwm() {
  pwmEnabled = false;
  if (!boardOk) return;
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    lastUs[i] = 0;
    pwm.setPWM(i, 0, 0);
  }
}

void enableAtHome() {
  if (!boardOk) {
    Serial.println(F("ERR NO_PCA9685"));
    return;
  }
  pwmEnabled = true;
  // Move one servo at a time to home (0.0 deg) with a longer gap to avoid inrush spikes.
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    tgtDeg[i] = CAL[i].homeDeg;
    writeServoDeg(i, CAL[i].homeDeg, true);
    delay(220);
  }
  lastRampMs = millis();
  Serial.println(F("OK ENABLED"));
}

void scanI2C() {
  Serial.print(F("OK"));
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print(F(" 0x"));
      if (addr < 16) Serial.print('0');
      Serial.print(addr, HEX);
    }
  }
  Serial.println();
}

bool verifyAndStripChecksum(char* line) {
  char* star = strchr(line, '*');
  if (!star) return true;  // allow plain interactive serial monitor commands
  if (strlen(star + 1) != 2) return false;
  uint8_t expected = (uint8_t)strtoul(star + 1, NULL, 16);
  uint8_t calc = 0;
  for (char* p = line; p < star; p++) {
    calc ^= (uint8_t)(*p);
  }
  if (calc != expected) return false;
  *star = '\0';
  return true;
}

void handleLine(char* line) {
  if (!line[0]) return;
  if (!verifyAndStripChecksum(line)) {
    Serial.println(F("ERR CHECKSUM"));
    return;
  }

  if (strcmp(line, "PING") == 0) {
    Serial.println(boardOk ? F("OK PONG") : F("ERR NO_PCA9685"));
    return;
  }
  if (strcmp(line, "SCAN") == 0) {
    scanI2C();
    return;
  }
  if (strcmp(line, "E") == 0) {
    enableAtHome();
    return;
  }
  if (strcmp(line, "D") == 0) {
    disableAllPwm();
    Serial.println(F("OK DISABLED"));
    return;
  }
  if (strcmp(line, "S") == 0) {
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
      tgtDeg[i] = curDeg[i];
    }
    Serial.println(F("OK STOP"));
    return;
  }

  char* cmd = strtok(line, " ");
  if (!cmd) return;

  if (strcmp(cmd, "U") == 0) {
    if (!boardOk) { Serial.println(F("ERR NO_PCA9685")); return; }
    char* chTok = strtok(NULL, " ");
    char* usTok = strtok(NULL, " ");
    if (!chTok || !usTok) { Serial.println(F("ERR ARGS")); return; }
    int ch = atoi(chTok);
    int us = atoi(usTok);
    if (ch < 0 || ch >= NUM_SERVOS) { Serial.println(F("ERR CH")); return; }
    us = constrain(us, (int)ABS_MIN_US, (int)ABS_MAX_US);
    pwmEnabled = true;
    lastUs[ch] = (uint16_t)us;
    pwm.writeMicroseconds((uint8_t)ch, (uint16_t)us);
    Serial.print(F("OK U "));
    Serial.print(ch);
    Serial.print(' ');
    Serial.println(us);
    return;
  }

  if (strcmp(cmd, "J") == 0) {
    if (!boardOk) { Serial.println(F("ERR NO_PCA9685")); return; }
    char* idxTok = strtok(NULL, " ");
    char* degTok = strtok(NULL, " ");
    if (!idxTok || !degTok) { Serial.println(F("ERR ARGS")); return; }
    int idx = atoi(idxTok);
    if (idx < 0 || idx >= NUM_SERVOS) { Serial.println(F("ERR IDX")); return; }
    float deg = atof(degTok) * 0.1f;
    pwmEnabled = true;
    tgtDeg[idx] = constrain(deg, CAL[idx].minDeg, CAL[idx].maxDeg);
    writeServoDeg((uint8_t)idx, tgtDeg[idx], false);
    Serial.println(F("OK"));
    return;
  }

  if (strcmp(cmd, "M") == 0) {
    if (!boardOk) { Serial.println(F("ERR NO_PCA9685")); return; }
    if (!pwmEnabled) { Serial.println(F("ERR DISABLED")); return; }
    float vals[NUM_SERVOS];
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
      char* tok = strtok(NULL, " ");
      if (!tok) { Serial.println(F("ERR ARGS")); return; }
      vals[i] = atof(tok) * 0.1f;
    }
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
      tgtDeg[i] = constrain(vals[i], CAL[i].minDeg, CAL[i].maxDeg);
      writeServoDeg(i, tgtDeg[i], false);
    }
    Serial.println(F("OK"));
    return;
  }

  Serial.println(F("ERR CMD"));
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
#ifdef WIRE_HAS_TIMEOUT
  Wire.setWireTimeout(25000, true);  // prevent infinite hang if SDA/SCL is loose or unpowered
#endif
  Wire.beginTransmission(PCA_ADDR);
  boardOk = (Wire.endTransmission() == 0);
  if (boardOk) {
    pwm.begin();
    pwm.setOscillatorFrequency(27000000);
    pwm.setPWMFreq(50);
    delay(10);
    // Start with all servo targets at 0.0 deg and PWM off until 'E' is received.
    for (uint8_t i = 0; i < NUM_SERVOS; i++) {
      curDeg[i] = CAL[i].homeDeg;
      tgtDeg[i] = CAL[i].homeDeg;
      lastUs[i] = 0;
      pwm.setPWM(i, 0, 0);
    }
    lastRampMs = millis();
  }
  Serial.println(boardOk ? F("OK READY") : F("ERR NO_PCA9685"));
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      rxBuf[rxLen] = '\0';
      handleLine(rxBuf);
      rxLen = 0;
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    }
  }
  updateRamp();
}