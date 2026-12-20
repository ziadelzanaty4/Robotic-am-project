/*
  servo_sweep.ino - moves each PCA9685 channel 0..5 by itself (+-15 deg around 90), slowly, one after the other.
  No PC program needed. Open the Serial Monitor (115200) to see which channel is being moved.
  Channel 0 = servo 1 (gripper) ... channel 5 = servo 6 (base).
  KEEP THE ARM CLEAR OF OBSTACLES and a hand on the servo power switch.
*/
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

void moveUs(int ch, int from, int to) {
  int step = (to > from) ? 5 : -5;
  for (int us = from; (step > 0) ? us <= to : us >= to; us += step) {
    pwm.writeMicroseconds(ch, us);
    delay(15);
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.beginTransmission(0x40);
  if (Wire.endTransmission() != 0) { Serial.println(F("NO_PCA9685 - check SDA/SCL/VCC/GND")); while (1); }
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  delay(10);
  Serial.println(F("start in 5 s"));
  delay(5000);
  for (int ch = 0; ch < 6; ch++) {          // one channel at a time = no big current spike
    Serial.print(F("channel ")); Serial.print(ch); Serial.print(F(" (servo ")); Serial.print(ch + 1); Serial.println(F(")"));
    pwm.writeMicroseconds(ch, 1500); delay(800);
    moveUs(ch, 1500, 1667); delay(300);     // about +15 deg
    moveUs(ch, 1667, 1333); delay(300);     // about -15 deg
    moveUs(ch, 1333, 1500); delay(800);
  }
  Serial.println(F("sweep done"));
}

void loop() {}
