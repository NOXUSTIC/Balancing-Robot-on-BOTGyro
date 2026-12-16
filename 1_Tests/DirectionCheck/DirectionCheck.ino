// Both wheels FORWARD 3 s, pause 2 s, both BACKWARD 3 s (same pins/signs as the balancing sketches).
const uint8_t PWMA = 25, AIN1 = 26, AIN2 = 27;
const uint8_t PWMB = 32, BIN1 = 33, BIN2 = 13;
const uint8_t STBY = 4;
const uint8_t ENC_L_A = 18, ENC_L_B = 19, ENC_R_A = 23, ENC_R_B = 17;
const int MOTOR_L_SIGN = +1, MOTOR_R_SIGN = -1;
const int ENC_L_SIGN = +1, ENC_R_SIGN = +1;
const int PWM = 120;

volatile long encL = 0, encR = 0;
void IRAM_ATTR isrL() { encL += (digitalRead(ENC_L_A) == digitalRead(ENC_L_B)) ? ENC_L_SIGN : -ENC_L_SIGN; }
void IRAM_ATTR isrR() { encR += (digitalRead(ENC_R_A) == digitalRead(ENC_R_B)) ? ENC_R_SIGN : -ENC_R_SIGN; }

void drive(uint8_t pwm, uint8_t in1, uint8_t in2, int s) {
  digitalWrite(in1, s > 0); digitalWrite(in2, s < 0); ledcWrite(pwm, abs(s));
}
void both(int s) { drive(PWMA, AIN1, AIN2, s * MOTOR_L_SIGN); drive(PWMB, BIN1, BIN2, s * MOTOR_R_SIGN); }

void phase(const char* name, int s) {
  long l0 = encL, r0 = encR;
  Serial.printf("\n>>> %s <<<\n", name);
  both(s);
  delay(3000);
  both(0);
  delay(500);
  Serial.printf("    counts: L %+ld   R %+ld   (both should be %s)\n",
                encL - l0, encR - r0, s > 0 ? "POSITIVE" : "NEGATIVE");
}

void setup() {
  Serial.begin(115200);
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT); digitalWrite(STBY, HIGH);
  ledcAttach(PWMA, 20000, 8); ledcAttach(PWMB, 20000, 8);
  both(0);
  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrR, CHANGE);
  Serial.println(F("\n===== DIRECTION CHECK - watch the wheels ====="));
  for (int i = 3; i > 0; --i) { Serial.printf("starting in %d...\n", i); delay(1000); }
  phase("BOTH FORWARD", PWM);
  delay(1500);
  phase("BOTH BACKWARD", -PWM);
  Serial.println(F("\n===== DONE ====="));
}
void loop() {}
