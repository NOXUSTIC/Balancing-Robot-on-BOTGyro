// Tilt test: same angle maths as the balancing sketches, plus raw axes so the
// right tilt axis can be identified. Motors are held off.
#include <BOTGyro.h>

const uint8_t PWMA = 25, AIN1 = 26, AIN2 = 27, PWMB = 32, BIN1 = 33, BIN2 = 13;
const float ALPHA = 0.99f;

BOTGyro imuLow(Wire, BOTGYRO_ADDR_LOW);
BOTGyro imuHigh(Wire, BOTGYRO_ADDR_HIGH);
BOTGyro* imu = nullptr;

float angle = 0;
uint32_t lastUs = 0, lastPrint = 0;

void setup() {
  Serial.begin(115200);
  // keep motors off
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW); digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW);
  pinMode(PWMA, OUTPUT); pinMode(PWMB, OUTPUT); digitalWrite(PWMA, LOW); digitalWrite(PWMB, LOW);
  delay(500);
  Serial.println(F("\n===== TILT TEST ====="));

  imuLow.setODR(208); imuLow.setFullScale(500); imuLow.setAccelFullScale(2);
  imuHigh.setODR(208); imuHigh.setFullScale(500); imuHigh.setAccelFullScale(2);
  if (imuLow.begin())       { imu = &imuLow;  Serial.println(F("IMU found at 0x6A")); }
  else if (imuHigh.begin()) { imu = &imuHigh; Serial.println(F("IMU found at 0x6B")); }
  else {
    Serial.println(F("IMU NOT FOUND - check SDA=21, SCL=22, VDD=3V3, GND"));
    while (1) delay(100);
  }

  Serial.println(F("Calibrating gyro - keep still..."));
  Serial.println(imu->calibrate(8000) ? F("calibration OK") : F("calibration FAILED (moved?) - continuing"));

  while (!imu->update()) {}
  angle = atan2(imu->getAccelY(), imu->getAccelZ()) * RAD_TO_DEG;
  lastUs = micros();
}

void loop() {
  if (!imu->update()) return;
  const uint32_t now = micros();
  float dt = (now - lastUs) * 1e-6f; lastUs = now;
  if (dt <= 0 || dt > 0.05f) dt = 0.005f;
  const float accAngle = atan2(imu->getAccelY(), imu->getAccelZ()) * RAD_TO_DEG;
  angle = ALPHA * (angle + imu->getRawX() * dt) + (1 - ALPHA) * accAngle;

  if (millis() - lastPrint >= 250) {
    lastPrint = millis();
    Serial.printf("t=%5.1fs  ANGLE %7.2f  (accel %7.2f)  gyro x%7.1f y%7.1f z%7.1f  accel x%5.2f y%5.2f z%5.2f\n",
                  millis() / 1000.0f, angle, accAngle,
                  imu->getRawX(), imu->getRawY(), imu->getRawZ(),
                  imu->getAccelX(), imu->getAccelY(), imu->getAccelZ());
  }
}
