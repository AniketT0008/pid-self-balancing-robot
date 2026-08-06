#include <Wire.h>

// --- MPU-6050 registers ---
const int MPU_ADDR = 0x68;
int16_t accX, accY, accZ, gyroX, gyroY, gyroZ;

// --- Motor pins (your actual wiring) ---
const int ENA = 15, IN1 = 19, IN2 = 18;  // Left motor
const int ENB = 16, IN3 = 5,  IN4 = 17;  // Right motor

const int freq = 5000;
const int resolution = 8;

// --- Motor compensation (tune based on your motors) ---
const int MIN_PWM = 60;       // adjust based on testing
float LEFT_SCALE = 1.0;
float RIGHT_SCALE = 1.15;     // adjust to match right motor's weaker response

// --- Complementary filter state ---
float pitch = 0;
unsigned long lastTime;
const float ALPHA = 0.98;

// --- PID state (live-tunable via Serial) ---
float Kp = 12, Ki = 0.3, Kd = 2.0;
float integral = 0;
float lastError = 0;
float setpoint = 0;  // set this to your robot's real balance angle after testing

void setup() {
  Serial.begin(115200);
  Wire.begin();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);

  ledcAttach(ENA, freq, resolution);
  ledcAttach(ENB, freq, resolution);

  lastTime = millis();
  delay(200);

  Serial.println("Ready. Commands: p<val> i<val> d<val> s<val> (setpoint) — e.g. p15");
}

void loop() {
  handleSerialTuning();
  readMPU();

  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  lastTime = now;

  float accelAngle = atan2(accY, accZ) * 180.0 / PI;
  float gyroRate = gyroX / 131.0;

  pitch = ALPHA * (pitch + gyroRate * dt) + (1 - ALPHA) * accelAngle;

  float error = setpoint - pitch;
  integral += error * dt;
  integral = constrain(integral, -50, 50);
  float derivative = (error - lastError) / dt;
  float output = Kp * error + Ki * integral + Kd * derivative;
  lastError = error;

  output = constrain(output, -255, 255);

  driveMotors(output);

  Serial.print("Pitch: "); Serial.print(pitch);
  Serial.print("  Output: "); Serial.print(output);
  Serial.print("  Kp:"); Serial.print(Kp);
  Serial.print(" Ki:"); Serial.print(Ki);
  Serial.print(" Kd:"); Serial.print(Kd);
  Serial.print(" SP:"); Serial.println(setpoint);

  delay(5);
}

void readMPU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  accX = Wire.read() << 8 | Wire.read();
  accY = Wire.read() << 8 | Wire.read();
  accZ = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();
  gyroX = Wire.read() << 8 | Wire.read();
  gyroY = Wire.read() << 8 | Wire.read();
  gyroZ = Wire.read() << 8 | Wire.read();
}

void driveMotors(float output) {
  int speed = abs(output);
  bool forward = output > 0;

  if (speed > 0) {
    speed = max(speed, MIN_PWM);
  }

  int leftSpeed = constrain((int)(speed * LEFT_SCALE), 0, 255);
  int rightSpeed = constrain((int)(speed * RIGHT_SCALE), 0, 255);

  digitalWrite(IN1, forward ? HIGH : LOW);
  digitalWrite(IN2, forward ? LOW : HIGH);
  ledcWrite(ENA, leftSpeed);

  digitalWrite(IN3, forward ? HIGH : LOW);
  digitalWrite(IN4, forward ? LOW : HIGH);
  ledcWrite(ENB, rightSpeed);
}

void handleSerialTuning() {
  if (Serial.available()) {
    char cmd = Serial.read();
    float val = Serial.parseFloat();
    switch (cmd) {
      case 'p': Kp = val; Serial.print("Kp set to "); Serial.println(Kp); break;
      case 'i': Ki = val; Serial.print("Ki set to "); Serial.println(Ki); break;
      case 'd': Kd = val; Serial.print("Kd set to "); Serial.println(Kd); break;
      case 's': setpoint = val; Serial.print("Setpoint set to "); Serial.println(setpoint); break;
    }
  }
}