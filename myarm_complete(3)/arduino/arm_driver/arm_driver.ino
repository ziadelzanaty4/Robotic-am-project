/*
  arm_driver.ino (v4) - 6 servos on a PCA9685 (I2C 0x40), controlled from the PC over USB serial.
  Wiring Uno/Nano: SDA->A4, SCL->A5, VCC->5V, GND->GND.  Servo power: separate 5-6 V supply on the PCA9685 V+ terminal,
  its GND joined to the Arduino GND.  Servo 1 (gripper) = channel 0 ... servo 6 (base) = channel 5.
  Library: "Adafruit PWM Servo Driver Library".
  Serial 115200:
    PING                          -> PONG
    S a1 a2 a3 a4 a5 a6 maxspeed  -> STREAMING move (used by ROS): sets targets and returns at once, no reply.
                                     Each servo follows its target smoothly at up to maxspeed deg/s.
    J a1 a2 a3 a4 a5 a6 speed     -> BLOCKING move (used by servo_tool.py): all servos arrive together, replies OK.
  Boot: prints READY, or NO_PCA9685 if the board is not found on I2C (wiring/power problem).
*/
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
const int N = 6;
float US_MIN[N] = {500, 500, 500, 500, 500, 500};
float US_MAX[N] = {2500, 2500, 2500, 2500, 2500, 2500};
// start pose servo1..6.  Best = the arm's REAL pose at power-up / the URDF zero pose, so the first move is tiny.
float cur[N] = {120, 90, 90, 0, 90, 90};
float tgt[N] = {120, 90, 90, 0, 90, 90};
float vmax = 60;                 // deg/s for streaming moves
bool moving = false, boardOk = false;
unsigned long lastUpd = 0;
char buf[96];
int len = 0;

void writeServo(int i, float deg) {
  if (!boardOk) return;
  deg = constrain(deg, 0, 180);
  pwm.writeMicroseconds(i, (uint16_t)(US_MIN[i] + (US_MAX[i] - US_MIN[i]) * deg / 180.0));
}

bool parseArgs(char* line, float* v) {            // "X a1 ... a6 speed"
  int n = 0;
  char* tok = strtok(line, " ");                  // skips the command letter
  while ((tok = strtok(NULL, " ")) != NULL && n < N + 1) v[n++] = atof(tok);
  return n == N + 1;
}

void stepOnce() {                                  // every 10 ms: move each servo toward its target
  float step = vmax * 0.01;
  bool any = false;
  for (int i = 0; i < N; i++) {
    float d = tgt[i] - cur[i];
    if (d > step)       cur[i] += step;
    else if (d < -step) cur[i] -= step;
    else if (d != 0)    cur[i] = tgt[i];
    else continue;
    writeServo(i, cur[i]);
    any = true;
  }
  moving = any;
}

void handle(char* line) {
  if (strcmp(line, "PING") == 0) { Serial.println(boardOk ? F("PONG") : F("PONG_NO_PCA9685")); return; }
  char cmd = line[0];
  if (cmd != 'J' && cmd != 'S') { Serial.println(F("ERR")); return; }
  if (!boardOk) { Serial.println(F("ERR_NO_PCA9685")); return; }
  float v[N + 1];
  if (!parseArgs(line, v)) { Serial.println(F("ERR_ARGS")); return; }
  float speed = v[N] < 1 ? 1 : v[N];

  if (cmd == 'S') {                                // streaming: just set targets, never block
    for (int i = 0; i < N; i++) tgt[i] = v[i];
    vmax = speed; moving = true;
    return;
  }
  float start[N], maxd = 0;                        // 'J': blocking, synchronized arrival
  for (int i = 0; i < N; i++) { start[i] = cur[i]; maxd = max(maxd, (float)fabs(v[i] - cur[i])); }
  unsigned long dur = (unsigned long)(1000.0 * maxd / speed);
  unsigned long t0 = millis();
  while (dur > 0) {
    unsigned long el = millis() - t0;
    float f = el >= dur ? 1.0 : (float)el / dur;
    for (int i = 0; i < N; i++) { cur[i] = start[i] + (v[i] - start[i]) * f; writeServo(i, cur[i]); }
    if (f >= 1.0) break;
    delay(5);
  }
  for (int i = 0; i < N; i++) { tgt[i] = cur[i] = v[i]; writeServo(i, cur[i]); }
  moving = false;
  Serial.println(F("OK"));
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.beginTransmission(0x40);
  boardOk = (Wire.endTransmission() == 0);
  if (boardOk) {
    pwm.begin();
    pwm.setOscillatorFrequency(27000000);
    pwm.setPWMFreq(50);
    delay(10);
    for (int i = 0; i < N; i++) { writeServo(i, cur[i]); delay(400); }   // one servo at a time = smaller current spike
  }
  Serial.println(boardOk ? F("READY") : F("NO_PCA9685"));
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { buf[len] = 0; if (len > 0) handle(buf); len = 0; }
    else if (len < (int)sizeof(buf) - 1) buf[len++] = c;
  }
  if (moving && millis() - lastUpd >= 10) { lastUpd = millis(); stepOnce(); }
}
