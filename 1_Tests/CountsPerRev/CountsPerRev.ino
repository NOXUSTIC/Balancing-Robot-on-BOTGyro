// CountsPerRev: motors OFF, prints the encoder counts so you can turn one
// wheel exactly one full turn by hand and read COUNTS_PER_REV.
// Uses the same x2 counting (both edges of C1) as the balancing sketches.
const uint8_t AIN1 = 26, AIN2 = 27, BIN1 = 33, BIN2 = 13, PWMA = 25, PWMB = 32;
const uint8_t ENC_L_A = 18, ENC_L_B = 19, ENC_R_A = 23, ENC_R_B = 17;
const int ENC_L_SIGN = +1, ENC_R_SIGN = +1;

volatile long encL = 0, encR = 0;
void IRAM_ATTR isrL() { encL += (digitalRead(ENC_L_A) == digitalRead(ENC_L_B)) ? ENC_L_SIGN : -ENC_L_SIGN; }
void IRAM_ATTR isrR() { encR += (digitalRead(ENC_R_A) == digitalRead(ENC_R_B)) ? ENC_R_SIGN : -ENC_R_SIGN; }

void setup() {
  Serial.begin(115200);
  const uint8_t outs[6] = {AIN1, AIN2, BIN1, BIN2, PWMA, PWMB};
  for (uint8_t p : outs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }   // motors off
  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrR, CHANGE);
  delay(300);
  Serial.println(F("\n===== COUNTS PER REV - motors OFF ====="));
  Serial.println(F("Turn ONE wheel exactly one full turn by hand, then hold it still."));
}

void loop() {
  static uint32_t last = 0;
  if (millis() - last >= 250) {
    last = millis();
    noInterrupts(); long l = encL, r = encR; interrupts();
    Serial.printf("t=%5.1fs  L %7ld   R %7ld\n", millis() / 1000.0f, l, r);
  }
}
