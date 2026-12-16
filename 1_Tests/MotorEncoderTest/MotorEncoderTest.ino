/*
 * BOTGyro - MotorEncoderTest  (ESP32 + TB6612FNG + 2 encoder motors)
 * ============================================================================
 *  Wiring check before balancing. Runs each motor forward and backward,
 *  prints live encoder counts, then a PASS/CHECK summary per wheel.
 *  After the test the motors stop and the counts keep printing, so you can
 *  turn the wheels by hand.
 *
 *  >>> LIFT THE WHEELS OFF THE GROUND before it starts. <<<
 *
 *  Same pins as SelfBalancingESP32 / SelfBalancingLearning. No IMU needed.
 *  Serial: 115200.  Send 'r' to run the test again.
 * ============================================================================
 */

const uint8_t PWMA = 25, AIN1 = 26, AIN2 = 27;   // left  motor
const uint8_t PWMB = 32, BIN1 = 33, BIN2 = 13;   // right motor
const uint8_t STBY = 4;
const uint8_t ENC_L_A = 18, ENC_L_B = 19;
const uint8_t ENC_R_A = 23, ENC_R_B = 17;

const int      TEST_PWM   = 150;    // 0..255
const uint32_t PHASE_MS   = 2000;
const uint32_t PWM_FREQ   = 20000;
const uint8_t  PWM_BITS   = 8;

volatile long encL = 0, encR = 0;
portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR isrLeft() {
  const bool a = digitalRead(ENC_L_A), b = digitalRead(ENC_L_B);
  portENTER_CRITICAL_ISR(&encMux);
  encL += (a == b) ? 1 : -1;
  portEXIT_CRITICAL_ISR(&encMux);
}
void IRAM_ATTR isrRight() {
  const bool a = digitalRead(ENC_R_A), b = digitalRead(ENC_R_B);
  portENTER_CRITICAL_ISR(&encMux);
  encR += (a == b) ? 1 : -1;
  portEXIT_CRITICAL_ISR(&encMux);
}
void readEnc(long& l, long& r) {
  portENTER_CRITICAL(&encMux); l = encL; r = encR; portEXIT_CRITICAL(&encMux);
}

void setupPwm(uint8_t pin, uint8_t ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch; ledcAttach(pin, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(ch, PWM_FREQ, PWM_BITS); ledcAttachPin(pin, ch);
#endif
}
void writePwm(uint8_t pin, uint8_t ch, int duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch; ledcWrite(pin, duty);
#else
  (void)pin; ledcWrite(ch, duty);
#endif
}
void drive(uint8_t pwm, uint8_t ch, uint8_t in1, uint8_t in2, int speed) {
  digitalWrite(in1, speed > 0 ? HIGH : LOW);
  digitalWrite(in2, speed < 0 ? HIGH : LOW);
  writePwm(pwm, ch, constrain(abs(speed), 0, 255));
}
void setMotors(int l, int r) {
  drive(PWMA, 0, AIN1, AIN2, l);
  drive(PWMB, 1, BIN1, BIN2, r);
}

// Runs one phase, prints live counts, returns how much each wheel moved.
void runPhase(const char* name, int l, int r, long& dL, long& dR) {
  Serial.printf("\n--- %s ---\n", name);
  long l0, r0; readEnc(l0, r0);
  long lp = l0, rp = r0;
  setMotors(l, r);
  const uint32_t start = millis();
  uint32_t last = start;
  while (millis() - start < PHASE_MS) {
    if (millis() - last >= 250) {
      const float dt = (millis() - last) / 1000.0f;
      last = millis();
      long lc, rc; readEnc(lc, rc);
      Serial.printf("  L count %7ld  speed %6.0f c/s  |  R count %7ld  speed %6.0f c/s\n",
                    lc, (lc - lp) / dt, rc, (rc - rp) / dt);
      lp = lc; rp = rc;
    }
  }
  setMotors(0, 0);
  delay(600);                       // let it coast to a stop
  long l1, r1; readEnc(l1, r1);
  dL = l1 - l0; dR = r1 - r0;
  Serial.printf("  moved: L %ld counts, R %ld counts\n", dL, dR);
}

void runTest() {
  Serial.println(F("\n========== MOTOR + ENCODER TEST =========="));
  Serial.println(F("Wheels must be OFF THE GROUND. Starting in 3 s..."));
  delay(3000);

  long lf, rf, lb, rb, x1, x2, y1, y2;
  runPhase("LEFT forward",   TEST_PWM, 0, lf, x1);
  runPhase("LEFT backward", -TEST_PWM, 0, lb, x2);
  runPhase("RIGHT forward",  0, TEST_PWM, y1, rf);
  runPhase("RIGHT backward", 0, -TEST_PWM, y2, rb);
  long bl, br;
  runPhase("BOTH forward",   TEST_PWM, TEST_PWM, bl, br);

  Serial.println(F("\n================ SUMMARY ================="));
  auto report = [](const char* wheel, long fwd, long back, long other1, long other2) {
    Serial.printf("%s wheel:\n", wheel);
    if (labs(fwd) < 20 && labs(back) < 20) {
      Serial.println(F("  FAIL - no encoder counts. Did the motor spin?"));
      Serial.println(F("     spun   -> check encoder C1/C2, VCC (3V3) and GND"));
      Serial.println(F("     didn't -> check motor M1/M2, PWM/IN pins, STBY, VM battery"));
      return;
    }
    if ((fwd > 0) == (back > 0)) {
      Serial.println(F("  CHECK - counts go the same way both directions:"));
      Serial.println(F("          C2 (the B channel) is probably not connected"));
    } else {
      Serial.printf("  OK - encoder counts both ways (%ld / %ld)\n", fwd, back);
    }
    const long a = labs(fwd), b = labs(back);
    if (a > 0 && b > 0 && (a > 2 * b || b > 2 * a))
      Serial.println(F("  CHECK - forward and backward very different (stiff gearbox or loose wire?)"));
    if (labs(other1) > 20 || labs(other2) > 20)
      Serial.println(F("  CHECK - the OTHER wheel's encoder moved too: encoder wires swapped/crossed?"));
  };
  report("LEFT ", lf, lb, y1, y2);
  report("RIGHT", rf, rb, x1, x2);

  Serial.println(F("\nDirection (watch the wheels during 'BOTH forward'):"));
  Serial.println(F("  - A wheel spun BACKWARD -> flip MOTOR_x_SIGN (or swap that motor's M1/M2)"));
  if (labs(bl) < 20 || labs(br) < 20) {
    Serial.println(F("  - Can't work out encoder directions: a wheel didn't count. Fix that first."));
    Serial.println(F("=========================================="));
    Serial.println(F("Motors off. Turn the wheels by hand to see counts. Send 'r' to rerun.\n"));
    return;
  }
  Serial.printf ("  - In 'BOTH forward': L counted %s, R counted %s\n",
                 bl >= 0 ? "UP" : "DOWN", br >= 0 ? "UP" : "DOWN");
  Serial.println(F("    Set ENC_L_SIGN / ENC_R_SIGN so both count UP when driving forward:"));
  Serial.printf ("    -> ENC_L_SIGN = %+d   ENC_R_SIGN = %+d\n", bl >= 0 ? 1 : -1, br >= 0 ? 1 : -1);
  Serial.println(F("    (only valid if both wheels really spun forward)"));
  Serial.println(F("=========================================="));
  Serial.println(F("Motors off. Turn the wheels by hand to see counts. Send 'r' to rerun.\n"));
}

void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  setupPwm(PWMA, 0); setupPwm(PWMB, 1);
  setMotors(0, 0);
  digitalWrite(STBY, HIGH);

  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeft,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRight, CHANGE);

  runTest();
}

void loop() {
  static uint32_t last = 0;
  static long lp = 0, rp = 0;
  if (Serial.available() && Serial.read() == 'r') runTest();
  if (millis() - last >= 500) {
    last = millis();
    long l, r; readEnc(l, r);
    if (l != lp || r != rp) Serial.printf("hand-turn: L %ld  R %ld\n", l, r);
    lp = l; rp = r;
  }
}
