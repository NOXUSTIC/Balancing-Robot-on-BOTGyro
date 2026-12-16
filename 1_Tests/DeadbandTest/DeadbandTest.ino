// DeadbandTest: WHEELS OFF THE GROUND. Slowly raises motor power from 0 and
// records the power at which each wheel starts to turn (static friction /
// gearbox "dead zone"), forward and backward. Result -> MOTOR_DEADBAND.
const uint8_t PWMA = 25, AIN1 = 26, AIN2 = 27;
const uint8_t PWMB = 32, BIN1 = 33, BIN2 = 13;
const uint8_t STBY = 4;
const uint8_t ENC_L_A = 18, ENC_L_B = 19, ENC_R_A = 23, ENC_R_B = 17;
const int MOTOR_L_SIGN = +1, MOTOR_R_SIGN = -1;

volatile long encL = 0, encR = 0;
void IRAM_ATTR isrL() { encL += (digitalRead(ENC_L_A) == digitalRead(ENC_L_B)) ? 1 : -1; }
void IRAM_ATTR isrR() { encR += (digitalRead(ENC_R_A) == digitalRead(ENC_R_B)) ? 1 : -1; }

void drive(uint8_t pwm, uint8_t in1, uint8_t in2, int s) {
  digitalWrite(in1, s > 0); digitalWrite(in2, s < 0); ledcWrite(pwm, abs(s));
}
void motorL(int s) { drive(PWMA, AIN1, AIN2, s * MOTOR_L_SIGN); }
void motorR(int s) { drive(PWMB, BIN1, BIN2, s * MOTOR_R_SIGN); }

// Ramp one motor 0 -> 120 in steps of 1 every 80 ms; return the first PWM at
// which the wheel keeps turning (>= 6 counts in one step), or -1.
int findStart(bool left, int dir) {
  volatile long* enc = left ? &encL : &encR;
  int found = -1;
  for (int pwm = 0; pwm <= 120; ++pwm) {
    if (left) motorL(dir * pwm); else motorR(dir * pwm);
    const long c0 = *enc;
    delay(80);
    if (labs(*enc - c0) >= 6) { found = pwm; break; }
  }
  motorL(0); motorR(0);
  delay(700);
  return found;
}

void setup() {
  Serial.begin(115200);
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT); digitalWrite(STBY, HIGH);
  ledcAttach(PWMA, 20000, 8); ledcAttach(PWMB, 20000, 8);
  motorL(0); motorR(0);
  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrR, CHANGE);

  Serial.println(F("\n===== DEADBAND TEST - wheels OFF the ground ====="));
  for (int i = 3; i > 0; --i) { Serial.printf("starting in %d...\n", i); delay(1000); }
  int r[4];
  r[0] = findStart(true,  +1); Serial.printf("LEFT  forward  starts at PWM %d\n", r[0]);
  r[1] = findStart(true,  -1); Serial.printf("LEFT  backward starts at PWM %d\n", r[1]);
  r[2] = findStart(false, +1); Serial.printf("RIGHT forward  starts at PWM %d\n", r[2]);
  r[3] = findStart(false, -1); Serial.printf("RIGHT backward starts at PWM %d\n", r[3]);
  int mx = 0; for (int v : r) if (v > mx) mx = v;
  Serial.printf("RESULT max start PWM = %d  -> suggested MOTOR_DEADBAND about %d\n", mx, (int)(mx * 0.8f));
  Serial.println(F("===== DONE ====="));
}

void loop() {}
