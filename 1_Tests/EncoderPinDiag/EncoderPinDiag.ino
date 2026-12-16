// Raw encoder pin diagnostic: counts every HIGH/LOW change on each encoder
// pin by fast polling (no interrupts), with the motor off and then running.
const uint8_t PWMA = 25, AIN1 = 26, AIN2 = 27;
const uint8_t PWMB = 32, BIN1 = 33, BIN2 = 13;
const uint8_t STBY = 4;
const uint8_t PINS[4] = {18, 19, 23, 17};
const char*   NAMES[4] = {"L C1 (18)", "L C2 (19)", "R C1 (23)", "R C2 (17)"};

void motor(uint8_t pwm, uint8_t in1, uint8_t in2, int s) {
  digitalWrite(in1, s > 0); digitalWrite(in2, s < 0);
  ledcWrite(pwm, abs(s));
}

void measure(const char* label, int l, int r) {
  motor(PWMA, AIN1, AIN2, l);
  motor(PWMB, BIN1, BIN2, r);
  delay(400);                                    // spin up
  uint32_t changes[4] = {0}, highs[4] = {0}, samples = 0;
  bool last[4];
  for (int i = 0; i < 4; ++i) last[i] = digitalRead(PINS[i]);
  const uint32_t t0 = millis();
  while (millis() - t0 < 2000) {
    for (int i = 0; i < 4; ++i) {
      const bool v = digitalRead(PINS[i]);
      if (v != last[i]) { ++changes[i]; last[i] = v; }
      highs[i] += v;
    }
    ++samples;
  }
  motor(PWMA, AIN1, AIN2, 0);
  motor(PWMB, BIN1, BIN2, 0);
  Serial.printf("\n--- %s ---\n", label);
  for (int i = 0; i < 4; ++i)
    Serial.printf("  %-10s changes/s %6lu   HIGH %3lu%% of the time\n",
                  NAMES[i], changes[i] / 2, (unsigned long)(100ULL * highs[i] / samples));
  delay(800);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println(F("\n===== ENCODER PIN DIAGNOSTIC ====="));
  Serial.printf("Chip: %s rev %d, PSRAM: %s\n", ESP.getChipModel(), ESP.getChipRevision(),
                psramFound() ? "YES (WROVER-type: GPIO16/17 are not usable!)" : "no");
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT); digitalWrite(STBY, HIGH);
  ledcAttach(PWMA, 20000, 8); ledcAttach(PWMB, 20000, 8);
  for (int i = 0; i < 4; ++i) pinMode(PINS[i], INPUT_PULLUP);
  delay(2000);
  measure("motors OFF", 0, 0);
  measure("LEFT motor running", 150, 0);
  measure("RIGHT motor running", 0, 150);
  Serial.println(F("\n===== DONE ====="));
}

void loop() {}
