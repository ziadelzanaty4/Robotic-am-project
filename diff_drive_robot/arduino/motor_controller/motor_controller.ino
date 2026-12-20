// Arduino firmware: reads "leftPWM,rightPWM\n" over USB serial (115200)
// and drives two DC motors through an L298N-style driver.
// Pins (change to match your wiring). ENA/ENB MUST be PWM pins (~).
const int ENA = 5;   // left motor PWM
const int IN1 = 7;
const int IN2 = 8;
const int ENB = 6;   // right motor PWM
const int IN3 = 9;
const int IN4 = 10;

const unsigned long TIMEOUT_MS = 500;   // stop if no command arrives
unsigned long lastCmd = 0;

void setMotor(int en, int inA, int inB, int pwm) {
  if (pwm > 0) {
    digitalWrite(inA, HIGH); digitalWrite(inB, LOW);
  } else if (pwm < 0) {
    digitalWrite(inA, LOW);  digitalWrite(inB, HIGH);
  } else {
    digitalWrite(inA, LOW);  digitalWrite(inB, LOW);
  }
  analogWrite(en, abs(pwm));
}

void stopMotors() {
  setMotor(ENA, IN1, IN2, 0);
  setMotor(ENB, IN3, IN4, 0);
}

void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopMotors();
  Serial.begin(115200);
  Serial.setTimeout(50);
  lastCmd = millis();
  Serial.println("Received: 0,0");
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    int comma = line.indexOf(',');
    if (comma > 0) {
      int left  = line.substring(0, comma).toInt();
      int right = line.substring(comma + 1).toInt();
      if (left >= -255 && left <= 255 && right >= -255 && right <= 255) {
        setMotor(ENA, IN1, IN2, left);
        setMotor(ENB, IN3, IN4, right);
        lastCmd = millis();
        Serial.print("Received: ");
        Serial.print(left);
        Serial.print(",");
        Serial.println(right);
      }
    }
  }
  // watchdog: stop safely when commands stop
  if (millis() - lastCmd > TIMEOUT_MS) {
    stopMotors();
  }
}
