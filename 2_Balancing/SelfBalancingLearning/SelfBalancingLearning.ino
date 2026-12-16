/*
 * BOTGyro - SelfBalancingLearning
 * ============================================================================
 *  A self-balancing robot (ESP32 + TB6612FNG + encoder motors) that keeps
 *  TUNING ITSELF while it balances. Built on the SelfBalancingESP32 example -
 *  same wiring, same balance controller - plus three learning parts:
 *
 *  1. IT LEARNS A MODEL OF ITSELF  (system identification, core 1, 50 Hz)
 *     While balancing, it records tilt, tilt rate, motor command and wheel
 *     speed, and fits a physics model with Recursive Least Squares:
 *        tilt acceleration  = q0 + q1*tilt + q2*motor + q3*wheelSpeed
 *        wheel acceleration =      p1*motor + p2*wheelSpeed
 *     The model keeps updating, so it follows battery voltage, payload, floor.
 *
 *  2. IT RUNS SIMULATIONS  (on the ESP32's second core, continuously)
 *     A background task simulates the robot using that model - including the
 *     exact same controller code, sensor noise, motor deadband and pushes -
 *     and searches for better gains with the Cross-Entropy Method (a
 *     population-based optimiser). Hundreds of simulated runs per cycle.
 *
 *  3. IT TESTS ON THE REAL ROBOT  (safe trial-and-error, core 1)
 *     Simulation is never fully accurate, so nothing from it is trusted
 *     blindly. The robot alternates 4-second test windows:
 *        BEST gains -> measure cost  |  CANDIDATE gains -> measure cost
 *     A candidate comes from the simulator, or is a small random variation
 *     of the best gains (a (1+1) evolution strategy). It is kept only if it
 *     really did better on the real robot. Every gain change is limited in
 *     size, a fall instantly reverts, and 3 falls in a row stop learning.
 *     Accepted gains are saved to flash, so learning continues after reboot.
 *
 *  "Cost" = how badly it balanced (lower is better):
 *     tilt error^2 + position drift^2 + motor effort^2 + wobble^2, fall = huge.
 *
 *  LEARNED:   KP KI KD (balance) and KS KX (speed/position)
 *  FIXED:     KT (heading) and all limits
 *
 *  >>> IT MUST ALREADY BALANCE BEFORE LEARNING CAN HELP.  Learning improves
 *  >>> a working robot; it cannot discover balance from nothing, and it
 *  >>> cannot fix wrong motor/encoder/angle directions. Do the checks and
 *  >>> rough tuning from SelfBalancingESP32 first. Expect some falls while it
 *  >>> experiments - test on a soft floor or with a loose safety tether.
 *
 *  WIRING  (identical to SelfBalancingESP32)
 *    IMU:   SDA -> 21  SCL -> 22  VDD -> 3V3  GND -> GND
 *    TB6612FNG: PWMA 25, AIN1 26, AIN2 27 | PWMB 32, BIN1 33, BIN2 13 |
 *               STBY 4 | VCC 3V3 | VM motor battery | AO1/AO2, BO1/BO2 motors
 *    Encoders:  left C1 18, C2 19 | right C1 23, C2 17 | VCC 3V3 | GND
 *
 *  SERIAL (115200 baud, one character):
 *    w/s/a/d  drive (learning pauses while driving)   x / space  stop
 *    l  learning on/off            m  simulator on/off
 *    p  print gains, model, stats  t  telemetry on/off (Serial Plotter)
 *    r  reset gains to defaults and erase what was learned
 *  Lines starting with '#' are learning messages.
 *
 *  Board: "ESP32 Dev Module" (esp32 core 2.x or 3.x). No extra libraries.
 * ============================================================================
 */

#include <BOTGyro.h>
#include <Preferences.h>

// ===========================================================================
//  Hardware (same as SelfBalancingESP32)
// ===========================================================================
const uint8_t PWMA = 25, AIN1 = 26, AIN2 = 27;   // left  motor
const uint8_t PWMB = 32, BIN1 = 33, BIN2 = 13;   // right motor
const uint8_t STBY = 4;
const int MOTOR_L_SIGN = +1;
const int MOTOR_R_SIGN = -1;   // right motor is mirrored (checked with DirectionCheck)
const uint32_t PWM_FREQ = 20000;
const uint8_t  PWM_BITS = 8;

const uint8_t ENC_L_A = 18, ENC_L_B = 19;
const uint8_t ENC_R_A = 23, ENC_R_B = 17;
const int ENC_L_SIGN = +1;   // re-measured after soldering (C1/C2 swapped)
const int ENC_R_SIGN = +1;   // re-measured after soldering (C1/C2 swapped)

const float COUNTS_PER_REV    = 716.0f;   // measured: one wheel turn by hand (2026-11-29)
const float WHEEL_DIAMETER_CM = 4.7f;   // 47 mm wheels (measured 2026-12-04)
const float CM_PER_COUNT      = (PI * WHEEL_DIAMETER_CM) / COUNTS_PER_REV;

// ===========================================================================
//  Controller settings
// ===========================================================================
float SETPOINT = -3.5f;         // deg - found by the robot itself: no creep at -3.5 (2026-11-30, battery on top). Creeps backward -> raise it, forward -> lower it.

// Gains the robot learns. Starting values = your hand-tuned values.
enum { G_KP, G_KI, G_KD, G_KS, G_KX, NG };
struct Gains { float k[NG]; };
const Gains DEFAULT_GAINS = {{ 22.0f, 120.0f, 0.45f, 0.28f, 0.06f }};   // tuned 2026-11-30
const Gains GAIN_MIN      = {{  5.0f,   0.0f, 0.1f, 0.00f, 0.00f }};
const Gains GAIN_MAX      = {{ 80.0f, 300.0f, 5.0f, 0.50f, 0.50f }};
// Smallest step size per gain (lets gains that start at 0 still move).
const Gains GAIN_FLOOR    = {{  1.0f,   5.0f, 0.05f, 0.01f, 0.01f }};
const char* GAIN_NAMES[NG] = { "KP", "KI", "KD", "KS", "KX" };

float KT = 1.5f;                      // heading gain (not learned)

const float ALPHA          = 0.99f;
const float FALL_LIMIT     = 45.0f;
const float RESTART_ANGLE  = 5.0f;
const float INTEGRAL_LIMIT = 1.0f;
const int   MOTOR_DEADBAND = 0;
const int   MAX_PWM        = 255;
const float MAX_LEAN       = 6.0f;
const float MAX_POS_ERROR  = 30.0f;
const int   MAX_TURN_PWM   = 60;
const float SPEED_FILTER   = 0.7f;
const float DRIVE_SPEED    = 15.0f;
const float TURN_SPEED     = 300.0f;
const uint16_t OUTER_PERIOD_MS = 20;

// ===========================================================================
//  Learning settings
// ===========================================================================
// Cost weights (what "good balance" means). Units: deg^2, cm^2, (PWM/255)^2.
const float W_POS        = 0.05f;     // 10 cm of drift  ~ 2.2 deg of tilt error
const float W_U          = 2.0f;      // full motor power ~ 1.4 deg of tilt error
const float W_RATE       = 0.002f;    // 20 deg/s wobble  ~ 0.9 deg of tilt error
const float FALL_PENALTY = 1000.0f;

// Real-robot trials
const uint32_t WINDOW_MS      = 4000; // length of each test window
const uint32_t SETTLE_MS      = 3000; // wait after standing up / driving
const uint32_t SWITCH_MS      = 600;  // wait after switching gains
const float    ACCEPT_MARGIN  = 0.03f;// candidate must be 3% better
const float    SIGMA_INIT     = 0.08f;// random step size (fraction of gain)
const float    SIGMA_MIN      = 0.02f;
const float    SIGMA_MAX      = 0.20f;
const float    MAX_STEP       = 0.15f;// max change per trial (fraction of gain)
const uint8_t  MAX_FALL_STREAK = 3;   // falls in a row -> learning stops
const int      DITHER_PWM     = 6;    // tiny motor jitter so the model can learn
const uint32_t SAVE_EVERY_MS  = 20000;// limit flash writes

// Model learning (RLS)
const float    RLS_FORGET      = 0.995f;  // ~4 s memory at 50 Hz
const uint32_t ID_MIN_SAMPLES  = 500;     // ~10 s of data before simulating
const float    ID_MAX_ANGLE    = 15.0f;   // only learn from near-upright data

// Simulator (second core)
const int      SIM_RATE_HZ    = 208;
const int      SIM_OUTER_DIV  = 4;        // outer loop every 4 steps (~52 Hz)
const float    SIM_SECONDS    = 4.0f;
const int      SIM_SCENARIOS  = 3;        // tilt start, push start, mid-run kick
const int      CEM_POP        = 20;
const int      CEM_ELITE      = 5;
const int      CEM_ITERS      = 12;
const float    SIM_MIN_GAIN   = 0.05f;    // propose only if sim says >=5% better
const uint32_t SIM_PAUSE_MS   = 3000;

// ===========================================================================
//  Globals
// ===========================================================================
BOTGyro gyro;
Preferences prefs;

volatile long encL = 0, encR = 0;
portMUX_TYPE encMux   = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE shareMux = portMUX_INITIALIZER_UNLOCKED;   // core 0 <-> core 1

// Balance state
float    angle = 0.0f, integral = 0.0f, targetAngle = 0.0f, pitchRate = 0.0f;
int      turnOutput = 0;
uint32_t lastUs = 0;
bool     fallen = false;

// Outer loop state
long     lastAvgCount = 0;
float    speedCms = 0.0f, positionCm = 0.0f;
float    driveCmd = 0.0f, turnCmd = 0.0f;
float    posTargetCm = 0.0f, headingTarget = 0.0f;
uint32_t lastOuterMs = 0, lastTelemetryMs = 0;
bool     telemetryOn = false;

// Gains
Gains bestGains;                      // best known (saved to flash)
Gains activeGains;                    // what the controller uses right now
Gains candGains;                      // being tested

// Real-robot learner
enum LearnState { L_OFF, L_SETTLE, L_BASE, L_CAND };
bool       learnEnabled = true;
LearnState learnState   = L_OFF;
LearnState afterSettle  = L_BASE;
uint32_t   phaseStart   = 0, settleLen = SETTLE_MS;
double     costSum = 0.0;
uint32_t   costN   = 0;
float      baseCost = 0.0f;
float      sigma    = SIGMA_INIT;
bool       candFromSim = false, lastWasSim = false;
uint8_t    fallStreak = 0;
uint32_t   trials = 0, accepts = 0, simAccepts = 0;
bool       saveDirty = false;
uint32_t   lastSaveMs = 0;
uint32_t   rngReal = 1;

// Model learning (RLS)
template <int N> struct RLS {
  float th[N], P[N][N];
  uint32_t n;
  void init() {
    for (int i = 0; i < N; ++i) { th[i] = 0; for (int j = 0; j < N; ++j) P[i][j] = (i == j) ? 1000.0f : 0.0f; }
    n = 0;
  }
  void update(const float* x, float y) {
    float Px[N], K[N], denom = RLS_FORGET, pred = 0;
    for (int i = 0; i < N; ++i) { Px[i] = 0; for (int j = 0; j < N; ++j) Px[i] += P[i][j] * x[j]; }
    for (int i = 0; i < N; ++i) { denom += x[i] * Px[i]; pred += th[i] * x[i]; }
    const float err = y - pred;
    for (int i = 0; i < N; ++i) { K[i] = Px[i] / denom; th[i] += K[i] * err; }
    float maxDiag = 0;
    for (int i = 0; i < N; ++i)
      for (int j = 0; j < N; ++j) P[i][j] = (P[i][j] - K[i] * Px[j]) / RLS_FORGET;
    for (int i = 0; i < N; ++i) if (P[i][i] > maxDiag) maxDiag = P[i][i];
    if (maxDiag > 1e4f) {               // stop covariance blow-up when data is boring
      const float s = 1e4f / maxDiag;
      for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) P[i][j] *= s;
    }
    ++n;
  }
};
RLS<4> rlsTilt;                       // q0..q3
RLS<2> rlsWheel;                      // p1, p2
double idSumTheta = 0, idSumOmega = 0, idSumU = 0;
uint32_t idCount = 0;
bool  prevWinValid = false;
float prevTheta = 0, prevOmega = 0, prevU = 0, prevSpeed = 0;
bool  modelWarned = false;

// Shared with the simulator task (guarded by shareMux)
struct Model { float q0, q1, q2, q3, p1, p2; bool valid; };
Model sharedModel = {0, 0, 0, 0, 0, 0, false};
Gains sharedBest;
Gains simProposal;
bool  simProposalReady = false;
float simPredGain = 0.0f;             // predicted improvement of proposal
volatile bool simEnabled = true;
volatile uint32_t simCycles = 0;
volatile float simLastBest = 0, simLastBase = 0;

// ===========================================================================
//  Shared controller code - used by BOTH the real robot and the simulator,
//  so the simulator tests exactly what will run.
// ===========================================================================
float innerStep(const Gains& G, float& integ, float ang, float rate, float target, float dt) {
  const float error = ang - target;
  integ = constrain(integ + error * dt, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  const float out = G.k[G_KP] * error + G.k[G_KI] * integ + G.k[G_KD] * rate;
  return constrain(out, (float)-MAX_PWM, (float)MAX_PWM);
}

float outerLean(const Gains& G, float speedErr, float posErr) {
  posErr = constrain(posErr, -MAX_POS_ERROR, MAX_POS_ERROR);
  return constrain(G.k[G_KS] * speedErr + G.k[G_KX] * posErr, -MAX_LEAN, MAX_LEAN);
}

int applyDeadband(int v) {
  if (v != 0 && abs(v) < MOTOR_DEADBAND) return (v > 0) ? MOTOR_DEADBAND : -MOTOR_DEADBAND;
  return v;
}

float stepCost(float tiltErr, float posErr, float uNorm, float rate) {
  return tiltErr * tiltErr + W_POS * posErr * posErr + W_U * uNorm * uNorm + W_RATE * rate * rate;
}

void clampGains(Gains& G) {
  for (int i = 0; i < NG; ++i) G.k[i] = constrain(G.k[i], GAIN_MIN.k[i], GAIN_MAX.k[i]);
}

// Fast random numbers (xorshift) + approximate normal distribution.
inline float urand(uint32_t& s) { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return (s >> 8) * (1.0f / 16777216.0f); }
inline float nrand(uint32_t& s) { return (urand(s) + urand(s) + urand(s) + urand(s) - 2.0f) * 1.7320508f; }

// ===========================================================================
//  Forward declarations
// ===========================================================================
void isrLeft();
void isrRight();
void readEncoders(long& l, long& r);
void resetEncoders();
void outerLoop();
void identify(float dt, float rawSpeed);
void publishModel();
void learnTick(uint32_t now);
void learnOnFall();
void learnOnRestart();
void startPhase(LearnState s, uint32_t now);
void startSettle(uint32_t len, LearnState next, uint32_t now);
void makeCandidate();
void judgeCandidate(float candCost);
void loadGains();
void saveGains();
void printStatus();
void handleSerial();
void simTask(void*);
void setupPwm(uint8_t pin, uint8_t channel);
void writePwm(uint8_t pin, uint8_t channel, int duty);
void setMotors(int output, int turn);
void stopMotors();
void drive(uint8_t pwmPin, uint8_t channel, uint8_t in1, uint8_t in2, int speed);

// ===========================================================================
//  Setup
// ===========================================================================
void setup() {
  Serial.begin(115200);

  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  setupPwm(PWMA, 0);
  setupPwm(PWMB, 1);
  stopMotors();
  digitalWrite(STBY, HIGH);

  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeft,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRight, CHANGE);

  rngReal = esp_random() | 1;
  loadGains();
  activeGains = bestGains;
  sharedBest  = bestGains;
  rlsTilt.init();
  rlsWheel.init();

  gyro.setODR(208.0f);
  gyro.setFullScale(500);
  gyro.setAccelFullScale(2);
  if (!gyro.begin()) {
    Serial.println(F("IMU not found - check wiring (SDA=21, SCL=22, 3V3)."));
    while (1) { delay(10); }
  }

  Serial.println(F("Hold the robot UPRIGHT and STILL - calibrating..."));
  gyro.calibrate();
  while (!gyro.update()) { ; }
  angle  = atan2(gyro.getAccelY(), gyro.getAccelZ()) * RAD_TO_DEG;
  lastUs = micros();

  resetEncoders();
  lastOuterMs = millis();

  // Simulator on core 0 (Arduino loop() runs on core 1), low priority.
  xTaskCreatePinnedToCore(simTask, "sim", 8192, nullptr, 1, nullptr, 0);

  Serial.println(F("Balancing with self-learning. 'p' = status, 'l' = learning on/off."));
  printStatus();
}

// ===========================================================================
//  Main loop (core 1)
// ===========================================================================
void loop() {
  handleSerial();

  if (millis() - lastOuterMs >= OUTER_PERIOD_MS) outerLoop();

  if (gyro.update()) {
    const uint32_t nowUs = micros();
    float dt = (nowUs - lastUs) * 1e-6f;
    lastUs = nowUs;
    if (dt <= 0 || dt > 0.05f) dt = 0.005f;

    const float accelAngle = atan2(gyro.getAccelY(), gyro.getAccelZ()) * RAD_TO_DEG;
    pitchRate = gyro.getRawX();
    angle = ALPHA * (angle + pitchRate * dt) + (1.0f - ALPHA) * accelAngle;

    if (fallen) {
      if (fabs(angle - SETPOINT) < RESTART_ANGLE) {
        fallen = false;
        integral = 0.0f;
        resetEncoders();
        learnOnRestart();
      }
    } else if (fabs(angle - SETPOINT) > FALL_LIMIT) {
      fallen = true;
      stopMotors();
      learnOnFall();
    } else {
      float out = innerStep(activeGains, integral, angle, pitchRate, targetAngle, dt);
      if (learnEnabled) out += (urand(rngReal) < 0.5f) ? DITHER_PWM : -DITHER_PWM;
      out = constrain(out, (float)-MAX_PWM, (float)MAX_PWM);
      setMotors((int)out, turnOutput);

      const float uNorm = out / MAX_PWM;
      if (learnState == L_BASE || learnState == L_CAND) {
        costSum += stepCost(angle - SETPOINT, positionCm - posTargetCm, uNorm, pitchRate);
        ++costN;
      }
      idSumTheta += angle; idSumOmega += pitchRate; idSumU += uNorm; ++idCount;
    }
  }

  // Save accepted gains to flash, but not too often.
  if (saveDirty && millis() - lastSaveMs >= SAVE_EVERY_MS) saveGains();

  if (telemetryOn && millis() - lastTelemetryMs >= 100) {
    lastTelemetryMs = millis();
    Serial.print(F("angle:"));   Serial.print(angle, 2);
    Serial.print(F(",target:")); Serial.print(targetAngle, 2);
    Serial.print(F(",speed:"));  Serial.print(speedCms, 1);
    Serial.print(F(",pos:"));    Serial.println(positionCm, 1);
  }
}

// ===========================================================================
//  Outer loop: speed/position, heading, model learning, trial scheduling
// ===========================================================================
void outerLoop() {
  const uint32_t nowMs = millis();
  const float dt = (nowMs - lastOuterMs) * 1e-3f;
  lastOuterMs = nowMs;

  long l, r;
  readEncoders(l, r);
  const long avgCount = (l + r) / 2;
  const float rawSpeed = (avgCount - lastAvgCount) * CM_PER_COUNT / dt;
  lastAvgCount = avgCount;
  speedCms   = SPEED_FILTER * speedCms + (1.0f - SPEED_FILTER) * rawSpeed;
  positionCm = avgCount * CM_PER_COUNT;

  identify(dt, rawSpeed);

  if (fallen) { targetAngle = SETPOINT; turnOutput = 0; return; }

  posTargetCm   += driveCmd * dt;
  headingTarget += turnCmd  * dt;
  targetAngle = SETPOINT - outerLean(activeGains, speedCms - driveCmd, positionCm - posTargetCm);

  const float headingError = (float)(l - r) - headingTarget;
  turnOutput = constrain((int)(KT * headingError), -MAX_TURN_PWM, MAX_TURN_PWM);

  learnTick(nowMs);
}

// ---------------------------------------------------------------------------
//  Model learning: fit the physics model from 20 ms window averages.
// ---------------------------------------------------------------------------
void identify(float dt, float rawSpeed) {
  const bool winValid = !fallen && idCount > 0 &&
                        fabs(idSumTheta / idCount - SETPOINT) < ID_MAX_ANGLE;
  float th = 0, om = 0, u = 0;
  if (winValid) { th = idSumTheta / idCount; om = idSumOmega / idCount; u = idSumU / idCount; }

  if (winValid && prevWinValid && dt > 0) {
    const float omDot = (om - prevOmega) / dt;          // tilt acceleration
    const float vDot  = (rawSpeed - prevSpeed) / dt;     // wheel acceleration
    const float thM = 0.5f * (th + prevTheta);
    const float uM  = 0.5f * (u + prevU);
    const float vM  = 0.5f * (rawSpeed + prevSpeed);
    const float xt[4] = { 1.0f, thM, uM, vM };
    const float xw[2] = { uM, vM };
    rlsTilt.update(xt, omDot);
    rlsWheel.update(xw, vDot);
    publishModel();
  }

  prevWinValid = winValid;
  prevTheta = th; prevOmega = om; prevU = u; prevSpeed = rawSpeed;
  idSumTheta = idSumOmega = idSumU = 0; idCount = 0;
}

void publishModel() {
  Model m;
  m.q0 = rlsTilt.th[0]; m.q1 = rlsTilt.th[1]; m.q2 = rlsTilt.th[2]; m.q3 = rlsTilt.th[3];
  m.p1 = rlsWheel.th[0]; m.p2 = rlsWheel.th[1];
  // Physics sanity: tips over by itself (q1>0), motor forward pushes tilt back
  // (q2<0), motor forward speeds wheels up (p1>0), wheels slow down (p2<0).
  const bool signsOk = m.q1 > 0 && m.q2 < 0 && m.p1 > 0 && m.p2 < 0;
  m.valid = rlsTilt.n >= ID_MIN_SAMPLES && signsOk;

  if (!signsOk && rlsTilt.n >= 3 * ID_MIN_SAMPLES && !modelWarned) {
    modelWarned = true;
    Serial.println(F("# model: signs look wrong - simulator stays off. Re-check motor,"));
    Serial.println(F("#        encoder and angle directions (SelfBalancingESP32 step 0)."));
  }
  portENTER_CRITICAL(&shareMux);
  sharedModel = m;
  portEXIT_CRITICAL(&shareMux);
}

// ===========================================================================
//  Real-robot learner:  BEST window -> CANDIDATE window -> keep the better
// ===========================================================================
void startPhase(LearnState s, uint32_t now) {
  learnState = s;
  phaseStart = now;
  costSum = 0.0;
  costN = 0;
}

void startSettle(uint32_t len, LearnState next, uint32_t now) {
  settleLen = len;
  afterSettle = next;
  startPhase(L_SETTLE, now);
}

void learnTick(uint32_t now) {
  if (!learnEnabled) {
    if (learnState != L_OFF) { activeGains = bestGains; learnState = L_OFF; }
    return;
  }
  // Driving changes the cost, so pause and wait until it is standing still.
  if (driveCmd != 0 || turnCmd != 0) {
    activeGains = bestGains;
    startSettle(SETTLE_MS, L_BASE, now);
    return;
  }

  switch (learnState) {
    case L_OFF:
      activeGains = bestGains;
      startSettle(SETTLE_MS, L_BASE, now);
      break;

    case L_SETTLE:
      if (now - phaseStart >= settleLen) startPhase(afterSettle, now);
      break;

    case L_BASE:
      if (now - phaseStart >= WINDOW_MS && costN > 0) {
        baseCost = costSum / costN;
        makeCandidate();
        activeGains = candGains;
        startSettle(SWITCH_MS, L_CAND, now);
      }
      break;

    case L_CAND:
      if (now - phaseStart >= WINDOW_MS && costN > 0) {
        judgeCandidate(costSum / costN);
        activeGains = bestGains;
        startSettle(SWITCH_MS, L_BASE, now);
      }
      break;
  }
}

void makeCandidate() {
  Gains prop;
  bool haveSim = false;
  portENTER_CRITICAL(&shareMux);
  if (simProposalReady && !lastWasSim) { prop = simProposal; simProposalReady = false; haveSim = true; }
  portEXIT_CRITICAL(&shareMux);

  candFromSim = haveSim;
  lastWasSim  = haveSim;
  for (int i = 0; i < NG; ++i) {
    const float scale = max(fabs(bestGains.k[i]), GAIN_FLOOR.k[i]);
    float step = haveSim ? (prop.k[i] - bestGains.k[i])          // simulator's idea
                         : sigma * scale * nrand(rngReal);       // random variation
    step = constrain(step, -MAX_STEP * scale, MAX_STEP * scale); // never a big jump
    candGains.k[i] = bestGains.k[i] + step;
  }
  clampGains(candGains);
}

void judgeCandidate(float candCost) {
  ++trials;
  fallStreak = 0;
  const bool better = candCost < baseCost * (1.0f - ACCEPT_MARGIN);
  Serial.print(F("# trial ")); Serial.print(trials);
  Serial.print(candFromSim ? F(" [sim]") : F(" [random]"));
  Serial.print(F(" cost ")); Serial.print(candCost, 3);
  Serial.print(F(" vs best ")); Serial.print(baseCost, 3);

  if (better) {
    bestGains = candGains;
    ++accepts;
    if (candFromSim) ++simAccepts;
    sigma = min(sigma * 1.5f, SIGMA_MAX);
    saveDirty = true;
    portENTER_CRITICAL(&shareMux);
    sharedBest = bestGains;
    portEXIT_CRITICAL(&shareMux);
    Serial.print(F(" -> KEPT  "));
    for (int i = 0; i < NG; ++i) {
      Serial.print(GAIN_NAMES[i]); Serial.print('='); Serial.print(bestGains.k[i], 3); Serial.print(' ');
    }
    Serial.println();
  } else {
    sigma = max(sigma * 0.9f, SIGMA_MIN);
    Serial.println(F(" -> rejected"));
  }
}

void learnOnFall() {
  if (!learnEnabled) return;
  if (learnState == L_CAND || (learnState == L_SETTLE && afterSettle == L_CAND)) {
    ++trials;
    sigma = max(sigma * 0.7f, SIGMA_MIN);
    Serial.print(F("# trial ")); Serial.print(trials);
    Serial.println(F(" FELL with candidate -> rejected, back to best gains"));
  } else {
    Serial.println(F("# fell with BEST gains (push, or gains need hand-tuning)"));
  }
  activeGains = bestGains;
  learnState = L_OFF;

  if (++fallStreak >= MAX_FALL_STREAK) {
    learnEnabled = false;
    Serial.println(F("# 3 falls in a row - LEARNING STOPPED. Check the robot, then press 'l'."));
  }
}

void learnOnRestart() {
  activeGains = bestGains;
  if (learnEnabled) startSettle(SETTLE_MS, L_BASE, millis());
}

// ===========================================================================
//  Simulator task (core 0): Cross-Entropy Method over the learned model
// ===========================================================================
float simulate(const Gains& G, const Model& m, float sp, int scenario, uint32_t seed) {
  uint32_t rng = (seed ^ (0x9E3779B9u * (scenario + 1))) | 1;
  const float dt = 1.0f / SIM_RATE_HZ;
  const int steps = (int)(SIM_SECONDS * SIM_RATE_HZ);

  float th = sp, om = 0, x = 0, v = 0;
  if (scenario == 0) th = sp + 3.0f;                 // starts tilted
  if (scenario == 1) { th = sp - 2.0f; v = 15.0f; }  // starts rolling
  float integ = 0, target = sp, speedF = 0, uPrev = 0, cost = 0;

  for (int k = 0; k < steps; ++k) {
    if (scenario == 2 && k == steps / 3) om += 40.0f;   // a push mid-run

    if (k % SIM_OUTER_DIV == 0) {
      speedF = SPEED_FILTER * speedF + (1.0f - SPEED_FILTER) * (v + 1.0f * nrand(rng));
      target = sp - outerLean(G, speedF, x);
    }
    const float out = innerStep(G, integ, th + 0.1f * nrand(rng), om + 0.5f * nrand(rng), target, dt);
    const float u = applyDeadband((int)out) / (float)MAX_PWM;

    // Learned physics, with one sample of actuation delay.
    const float vDot  = m.p1 * uPrev + m.p2 * v;
    const float omDot = m.q0 + m.q1 * th + m.q2 * uPrev + m.q3 * v;
    v  += vDot * dt;  x  += v * dt;
    om += omDot * dt; th += om * dt;
    uPrev = u;

    cost += stepCost(th - sp, x, u, om);
    if (!(fabs(th - sp) < FALL_LIMIT)) return FALL_PENALTY * (2.0f - (float)k / steps);
  }
  return cost / steps;
}

float simCost(const Gains& G, const Model& m, float sp, uint32_t seed) {
  float c = 0;
  for (int s = 0; s < SIM_SCENARIOS; ++s) c += simulate(G, m, sp, s, seed);
  return c / SIM_SCENARIOS;
}

void simTask(void*) {
  uint32_t rng = esp_random() | 1;
  Gains pop[CEM_POP];
  float cost[CEM_POP];
  int   idx[CEM_POP];

  for (;;) {
    if (!simEnabled) { vTaskDelay(pdMS_TO_TICKS(500)); continue; }

    Model m; Gains best; float sp;
    portENTER_CRITICAL(&shareMux);
    m = sharedModel; best = sharedBest; sp = SETPOINT;
    portEXIT_CRITICAL(&shareMux);
    if (!m.valid) { vTaskDelay(pdMS_TO_TICKS(1000)); continue; }

    // Start the search around the current best real-world gains.
    Gains mean = best, sd;
    for (int i = 0; i < NG; ++i) sd.k[i] = max(fabs(best.k[i]) * 0.2f, GAIN_FLOOR.k[i]);
    Gains found = best;
    float foundCost = 1e30f;

    for (int it = 0; it < CEM_ITERS && simEnabled; ++it) {
      const uint32_t seed = rng = rng * 1664525u + 1013904223u;   // same noise for all
      for (int p = 0; p < CEM_POP; ++p) {
        for (int i = 0; i < NG; ++i) pop[p].k[i] = mean.k[i] + sd.k[i] * nrand(rng);
        clampGains(pop[p]);
        cost[p] = simCost(pop[p], m, sp, seed);
        idx[p] = p;
        if (cost[p] < foundCost) { foundCost = cost[p]; found = pop[p]; }
        vTaskDelay(1);                                   // let core 0 breathe
      }
      // Sort by cost (small array - insertion sort).
      for (int a = 1; a < CEM_POP; ++a)
        for (int b = a; b > 0 && cost[idx[b]] < cost[idx[b - 1]]; --b) { int t = idx[b]; idx[b] = idx[b - 1]; idx[b - 1] = t; }
      // New mean / spread from the elite few.
      for (int i = 0; i < NG; ++i) {
        float mu = 0, var = 0;
        for (int e = 0; e < CEM_ELITE; ++e) mu += pop[idx[e]].k[i];
        mu /= CEM_ELITE;
        for (int e = 0; e < CEM_ELITE; ++e) { const float d = pop[idx[e]].k[i] - mu; var += d * d; }
        mean.k[i] = mu;
        sd.k[i] = max(sqrtf(var / CEM_ELITE), 0.25f * GAIN_FLOOR.k[i]);
      }
    }

    // Fair final comparison on fresh, identical noise.
    const uint32_t seed = rng = rng * 1664525u + 1013904223u;
    const float cBest  = simCost(best,  m, sp, seed);
    const float cFound = simCost(found, m, sp, seed);
    simCycles = simCycles + 1;
    simLastBest = cFound; simLastBase = cBest;

    if (cFound < cBest * (1.0f - SIM_MIN_GAIN)) {
      portENTER_CRITICAL(&shareMux);
      simProposal = found;
      simProposalReady = true;
      simPredGain = 1.0f - cFound / cBest;
      portEXIT_CRITICAL(&shareMux);
    }
    vTaskDelay(pdMS_TO_TICKS(SIM_PAUSE_MS));
  }
}

// ===========================================================================
//  Flash storage
// ===========================================================================
const uint32_t GAINS_MAGIC = 0xB0761A01;

void loadGains() {
  bestGains = DEFAULT_GAINS;
  prefs.begin("botlearn", true);
  if (prefs.getUInt("magic", 0) == GAINS_MAGIC &&
      prefs.getBytes("gains", &bestGains, sizeof(bestGains)) == sizeof(bestGains)) {
    clampGains(bestGains);
    Serial.println(F("# loaded learned gains from flash"));
  } else {
    bestGains = DEFAULT_GAINS;
  }
  prefs.end();
}

void saveGains() {
  prefs.begin("botlearn", false);
  prefs.putUInt("magic", GAINS_MAGIC);
  prefs.putBytes("gains", &bestGains, sizeof(bestGains));
  prefs.end();
  saveDirty = false;
  lastSaveMs = millis();
  Serial.println(F("# saved gains to flash"));
}

// ===========================================================================
//  Serial
// ===========================================================================
void printStatus() {
  Serial.println(F("# ---- status ----"));
  Serial.print(F("# best gains: "));
  for (int i = 0; i < NG; ++i) { Serial.print(GAIN_NAMES[i]); Serial.print('='); Serial.print(bestGains.k[i], 3); Serial.print(' '); }
  Serial.println();
  Serial.print(F("# learning: ")); Serial.print(learnEnabled ? F("ON") : F("OFF"));
  Serial.print(F("  trials=")); Serial.print(trials);
  Serial.print(F("  kept=")); Serial.print(accepts);
  Serial.print(F(" (from sim ")); Serial.print(simAccepts);
  Serial.print(F(")  step=")); Serial.println(sigma, 3);

  Model m;
  portENTER_CRITICAL(&shareMux);
  m = sharedModel;
  portEXIT_CRITICAL(&shareMux);
  Serial.print(F("# model: ")); Serial.print(m.valid ? F("valid") : F("not ready"));
  Serial.print(F("  samples=")); Serial.print(rlsTilt.n);
  Serial.print(F("  q0=")); Serial.print(m.q0, 2);
  Serial.print(F(" q1=")); Serial.print(m.q1, 2);
  Serial.print(F(" q2=")); Serial.print(m.q2, 1);
  Serial.print(F(" q3=")); Serial.print(m.q3, 2);
  Serial.print(F(" p1=")); Serial.print(m.p1, 1);
  Serial.print(F(" p2=")); Serial.println(m.p2, 2);
  Serial.print(F("# simulator: ")); Serial.print(simEnabled ? F("ON") : F("OFF"));
  Serial.print(F("  cycles=")); Serial.print(simCycles);
  Serial.print(F("  last: best ")); Serial.print(simLastBase, 3);
  Serial.print(F(" -> found ")); Serial.println(simLastBest, 3);
}

void handleSerial() {
  while (Serial.available()) {
    switch (Serial.read()) {
      case 'w': driveCmd =  DRIVE_SPEED; turnCmd = 0;           break;
      case 's': driveCmd = -DRIVE_SPEED; turnCmd = 0;           break;
      case 'a': driveCmd = 0;            turnCmd = -TURN_SPEED; break;
      case 'd': driveCmd = 0;            turnCmd =  TURN_SPEED; break;
      case 'x':
      case ' ': {
        driveCmd = 0; turnCmd = 0;
        posTargetCm = positionCm;
        long l, r; readEncoders(l, r);
        headingTarget = (float)(l - r);
        break;
      }
      case 'l':
        learnEnabled = !learnEnabled;
        fallStreak = 0;
        Serial.println(learnEnabled ? F("# learning ON") : F("# learning OFF (using best gains)"));
        break;
      case 'm':
        simEnabled = !simEnabled;
        Serial.println(simEnabled ? F("# simulator ON") : F("# simulator OFF"));
        break;
      case 't': telemetryOn = !telemetryOn; break;
      case 'p': printStatus(); break;
      case 'r':
        bestGains = DEFAULT_GAINS;
        activeGains = bestGains;
        sigma = SIGMA_INIT;
        trials = accepts = simAccepts = 0;
        portENTER_CRITICAL(&shareMux);
        sharedBest = bestGains;
        simProposalReady = false;
        portEXIT_CRITICAL(&shareMux);
        prefs.begin("botlearn", false); prefs.clear(); prefs.end();
        saveDirty = false;
        learnState = L_OFF;
        Serial.println(F("# reset to default gains, learned gains erased"));
        break;
    }
  }
}

// ===========================================================================
//  Encoders
// ===========================================================================
void IRAM_ATTR isrLeft() {
  const bool a = digitalRead(ENC_L_A), b = digitalRead(ENC_L_B);
  portENTER_CRITICAL_ISR(&encMux);
  encL += (a == b) ? ENC_L_SIGN : -ENC_L_SIGN;
  portEXIT_CRITICAL_ISR(&encMux);
}

void IRAM_ATTR isrRight() {
  const bool a = digitalRead(ENC_R_A), b = digitalRead(ENC_R_B);
  portENTER_CRITICAL_ISR(&encMux);
  encR += (a == b) ? ENC_R_SIGN : -ENC_R_SIGN;
  portEXIT_CRITICAL_ISR(&encMux);
}

void readEncoders(long& l, long& r) {
  portENTER_CRITICAL(&encMux);
  l = encL; r = encR;
  portEXIT_CRITICAL(&encMux);
}

void resetEncoders() {
  portENTER_CRITICAL(&encMux);
  encL = 0; encR = 0;
  portEXIT_CRITICAL(&encMux);
  lastAvgCount = 0;
  speedCms = positionCm = posTargetCm = headingTarget = 0.0f;
  driveCmd = turnCmd = 0.0f;
  turnOutput = 0;
  targetAngle = SETPOINT;
  prevWinValid = false;
}

// ===========================================================================
//  PWM + motors (TB6612FNG)
// ===========================================================================
void setupPwm(uint8_t pin, uint8_t channel) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcAttach(pin, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(channel, PWM_FREQ, PWM_BITS);
  ledcAttachPin(pin, channel);
#endif
}

void writePwm(uint8_t pin, uint8_t channel, int duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(channel, duty);
#endif
}

void setMotors(int output, int turn) {
  const int left  = applyDeadband(constrain(output - turn, -MAX_PWM, MAX_PWM));
  const int right = applyDeadband(constrain(output + turn, -MAX_PWM, MAX_PWM));
  drive(PWMA, 0, AIN1, AIN2, left  * MOTOR_L_SIGN);
  drive(PWMB, 1, BIN1, BIN2, right * MOTOR_R_SIGN);
}

void stopMotors() {
  digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW);
  writePwm(PWMA, 0, 0);
  writePwm(PWMB, 1, 0);
}

void drive(uint8_t pwmPin, uint8_t channel, uint8_t in1, uint8_t in2, int speed) {
  const bool forward = (speed >= 0);
  const int  duty = constrain(abs(speed), 0, MAX_PWM);
  digitalWrite(in1, forward ? HIGH : LOW);
  digitalWrite(in2, forward ? LOW  : HIGH);
  writePwm(pwmPin, channel, duty);
}

/*
 * ============================================================================
 *  HOW TO USE
 * ============================================================================
 *  1. Get the robot balancing with SelfBalancingESP32 first (directions
 *     checked, KP/KI/KD/KS/KX roughly tuned). Copy those gains into
 *     DEFAULT_GAINS above.
 *  2. Upload this sketch. Stand the robot up and leave it alone. Every ~9 s
 *     it finishes one trial and prints '# trial ...'.
 *  3. After ~10 s of balancing the model becomes valid ('p' shows it) and the
 *     simulator starts proposing gains - those trials are marked [sim].
 *  4. The cost should trend down over a few minutes. When almost every trial
 *     is 'rejected' and 'step' sits near 0.02, it has found its sweet spot
 *     for the current conditions. It keeps checking, so if you change the
 *     battery or add weight it will adapt again.
 *  5. Learned gains survive reboots. Press 'r' to forget them.
 *
 *  TIPS
 *  - Don't push it during trials unless you want it to learn push recovery:
 *    random pushes make the two windows unfair and slow learning down.
 *  - Change W_POS / W_U / W_RATE to change what "good" means, e.g. raise
 *    W_POS if you care more about staying exactly in place.
 *  - "# model: signs look wrong" means a direction is reversed. Fix it - the
 *    simulator and the real robot are both relying on those signs.
 * ============================================================================
 */
