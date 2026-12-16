// Wheel reaction test: tip forward -> wheels forward, tip back -> wheels back.
// Low power only, cuts out past 45 deg. Same pins/signs as the balancing sketches.
#include <BOTGyro.h>

const uint8_t PWMA = 25, AIN1 = 26, AIN2 = 27;
const uint8_t PWMB = 32, BIN1 = 33, BIN2 = 13;
const uint8_t STBY = 4;
const int MOTOR_L_SIGN = +1, MOTOR_R_SIGN = -1;
const float ALPHA = 0.99f;
const float GAIN = 6.0f;        // PWM per degree
const float DEADZONE = 3.0f;    // deg - no movement near upright
const int   MAX_TEST_PWM = 90;  // low power
const float CUTOFF = 45.0f;
const float UPRIGHT_REF = -1.7f; // deg - robot upright (from TiltTest)

BOTGyro gyro;
float angle = 0, ref = 0;
uint32_t lastUs = 0, lastPrint = 0;

void drive(uint8_t pwm, uint8_t in1, uint8_t in2, int s) {
  digitalWrite(in1, s > 0); digitalWrite(in2, s < 0); ledcWrite(pwm, abs(s));
}
void both(int s) { drive(PWMA, AIN1, AIN2, s * MOTOR_L_SIGN); drive(PWMB, BIN1, BIN2, s * MOTOR_R_SIGN); }

void setup() {
  Serial.begin(115200);
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT); digitalWrite(STBY, HIGH);
  ledcAttach(PWMA, 20000, 8); ledcAttach(PWMB, 20000, 8);
  both(0);
  delay(300);
  Serial.println(F("\n===== WHEEL REACTION TEST ====="));
  gyro.setODR(208); gyro.setFullScale(500); gyro.setAccelFullScale(2);
  if (!gyro.begin()) { Serial.println(F("IMU NOT FOUND")); while (1) delay(100); }
  Serial.println(F("Hold UPRIGHT and still - calibrating..."));
  Serial.println(gyro.calibrate(5000) ? F("calibration OK") : F("calibration skipped (moving) - bias is tiny anyway"));
  while (!gyro.update()) {}
  angle = atan2(gyro.getAccelY(), gyro.getAccelZ()) * RAD_TO_DEG;
  // average the upright angle for 1 s -> reference
  float sum = 0; int n = 0; uint32_t t0 = millis(); lastUs = micros();
  while (millis() - t0 < 1000) {
    if (!gyro.update()) continue;
    const uint32_t now = micros(); float dt = (now - lastUs) * 1e-6f; lastUs = now;
    const float acc = atan2(gyro.getAccelY(), gyro.getAccelZ()) * RAD_TO_DEG;
    angle = ALPHA * (angle + gyro.getRawX() * dt) + (1 - ALPHA) * acc;
    sum += angle; ++n;
  }
  // Fixed upright reference: the angle measured with the robot at rest
  // (TiltTest, before and after soldering). Not taken from how it is held
  // at startup, because holding it perfectly upright by hand is hard.
  (void)sum; (void)n;
  ref = UPRIGHT_REF;
  Serial.printf("upright reference = %.2f deg (fixed). MOTORS ACTIVE - tip forward / backward now.\n", ref);
}

void loop() {
  if (!gyro.update()) return;
  const uint32_t now = micros(); float dt = (now - lastUs) * 1e-6f; lastUs = now;
  if (dt <= 0 || dt > 0.05f) dt = 0.005f;
  const float acc = atan2(gyro.getAccelY(), gyro.getAccelZ()) * RAD_TO_DEG;
  angle = ALPHA * (angle + gyro.getRawX() * dt) + (1 - ALPHA) * acc;

  const float tilt = angle - ref;
  int pwm = 0;
  const char* state;
  if (fabs(tilt) > CUTOFF)        { pwm = 0; state = "CUT OUT (>45)"; }
  else if (fabs(tilt) < DEADZONE) { pwm = 0; state = "upright - still"; }
  else {
    const float e = tilt > 0 ? tilt - DEADZONE : tilt + DEADZONE;
    pwm = constrain((int)(GAIN * e), -MAX_TEST_PWM, MAX_TEST_PWM);
    if (tilt > 0 && pwm < 40)  pwm = 40;          // enough to turn the wheels
    if (tilt < 0 && pwm > -40) pwm = -40;
    state = tilt > 0 ? "tilt FORWARD  -> wheels FORWARD" : "tilt BACKWARD -> wheels BACKWARD";
  }
  both(pwm);

  if (millis() - lastPrint >= 250) {
    lastPrint = millis();
    // Other IMU axis, for information only: if THIS changes when you tip the
    // robot forward (and 'tilt' doesn't), the IMU is turned 90 deg on the board.
    const float otherAxis = atan2(gyro.getAccelX(), gyro.getAccelZ()) * RAD_TO_DEG;
    Serial.printf("t=%5.1fs  tilt %+7.2f  pwm %+4d  %-32s | other axis %+7.2f\n",
                  millis() / 1000.0f, tilt, pwm, state, otherAxis);
  }
}
