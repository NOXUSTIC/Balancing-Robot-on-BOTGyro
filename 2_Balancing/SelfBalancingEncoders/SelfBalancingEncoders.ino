/*
 * BOTGyro - SelfBalancingEncoders
 * ============================================================================
 *  A two-wheel self-balancing robot that uses WHEEL ENCODERS so it stays in
 *  place, resists pushes, drives straight and can be driven over Serial.
 *
 *  HOW IT WORKS  (two control loops, one inside the other)
 *
 *    INNER loop - BALANCE (runs on every IMU sample, ~208 Hz)
 *      Same as the SelfBalancingRobot example: a complementary filter fuses
 *      gyro + accelerometer into a tilt angle, and a PID drives the wheels to
 *      hold that angle at TARGET ANGLE.
 *
 *    OUTER loop - POSITION / SPEED (runs every 20 ms, 50 Hz)
 *      Reads the encoders and works out how fast and how far the robot has
 *      rolled. It then nudges TARGET ANGLE:
 *        rolling forward  -> target leans slightly BACK  -> robot slows down
 *        too far forward  -> target leans slightly BACK  -> robot returns
 *      targetAngle = SETPOINT - (KS * speedError + KX * positionError)
 *      This is what stops the slow drift a gyro-only robot has.
 *
 *    HEADING loop (also 50 Hz)
 *      Compares the left and right wheel counts and adds a small difference
 *      to the motors so the robot doesn't slowly turn.
 *
 *  HARDWARE
 *    - Arduino Nano
 *    - ASM330LHH IMU (I2C: SDA->A4, SCL->A5, VDD->3V3, GND->GND)
 *    - L298N (or similar) dual H-bridge
 *    - 2 DC gear motors WITH quadrature encoders (e.g. JGA25-370, N20 + encoder)
 *    - Battery pack for the motors
 *
 *  WIRING
 *    Motors (same as the SelfBalancingRobot example):
 *      Left : ENA=D9  IN1=D8  IN2=D7       Right: ENB=D10 IN3=D12 IN4=D11
 *    Encoders (the A channels MUST be on D2/D3 - the Nano's interrupt pins):
 *      Left : A -> D2   B -> D4
 *      Right: A -> D3   B -> D5
 *      Encoder VCC -> 5V, GND -> GND (check your encoder's voltage).
 *
 *  SERIAL DRIVING (115200 baud, send one character):
 *      w = forward   s = backward   a = turn left   d = turn right
 *      x or space = stop
 *
 *  >>> A STARTING FRAMEWORK - every value below must be tuned for YOUR robot.
 *  >>> Follow the TUNING ORDER at the bottom of this file.
 *
 * No external libraries needed - uses the built-in Wire library.
 * ============================================================================
 */

#include <BOTGyro.h>

// ---------------------------------------------------------------------------
//  Motor driver pins (L298N).  Avoid A4/A5 (I2C) and 0/1 (Serial).
// ---------------------------------------------------------------------------
const uint8_t ENA = 9,  IN1 = 8,  IN2 = 7;    // left  motor  (ENA must be PWM)
const uint8_t ENB = 10, IN3 = 12, IN4 = 11;   // right motor  (ENB must be PWM)

// If a wheel spins the wrong way, flip its sign here (or swap its two wires).
const int MOTOR_L_SIGN = +1;
const int MOTOR_R_SIGN = +1;

// ---------------------------------------------------------------------------
//  Encoder pins.  A channels on interrupt pins D2/D3.
// ---------------------------------------------------------------------------
const uint8_t ENC_L_A = 2, ENC_L_B = 4;
const uint8_t ENC_R_A = 3, ENC_R_B = 5;

// Each wheel's count must go UP when the robot rolls FORWARD.
// The two motors face opposite ways, so one of these is usually -1.
const int ENC_L_SIGN = +1;
const int ENC_R_SIGN = -1;

// Counts for ONE full WHEEL turn, as counted by this sketch (x2 decoding:
// both edges of channel A). = 2 x encoder pulses per motor turn x gear ratio.
// Easiest: tip the robot over, turn one wheel exactly once by hand, and read
// the 'posL' / 'posR' change in the Serial Monitor (shown in cm - see below).
const float COUNTS_PER_REV    = 716.0f;   // measured on this robot (2026-11-29); generic: 11 PPR x 2 x 34:1 = 748
const float WHEEL_DIAMETER_CM = 4.7f;     // 47 mm wheels (measured 2026-12-04)
const float CM_PER_COUNT      = (PI * WHEEL_DIAMETER_CM) / COUNTS_PER_REV;

// ---------------------------------------------------------------------------
//  INNER loop (balance) tuning - same meaning as the SelfBalancingRobot example
// ---------------------------------------------------------------------------
float SETPOINT = 0.0f;          // balance angle (deg) with the robot standing still

float KP = 22.0f;               // proportional : stiffness
float KI = 120.0f;              // integral     : kills lean (can often be lowered
                                //                once the outer loop is working)
float KD = 0.9f;                // derivative   : damping

const float ALPHA          = 0.99f;   // complementary filter (0.99 suits 208 Hz)
const float FALL_LIMIT     = 45.0f;   // deg from SETPOINT -> "fallen", cut motors
const float RESTART_ANGLE  = 5.0f;    // stand it up within this many deg to restart
const float INTEGRAL_LIMIT = 1.0f;    // anti-windup clamp on the integral
const int   MOTOR_DEADBAND = 0;       // min PWM to overcome stiction (try 10-40)
const int   MAX_PWM        = 255;

// ---------------------------------------------------------------------------
//  OUTER loop (encoders) tuning.  Start with KS = KX = KT = 0 (see bottom).
// ---------------------------------------------------------------------------
float KS = 0.08f;               // deg of lean per cm/s of speed error
float KX = 0.10f;               // deg of lean per cm of position error
float KT = 1.5f;                // PWM per count of left/right difference (heading)

const float MAX_LEAN      = 6.0f;     // outer loop may move the target by +/- this
const float MAX_POS_ERROR = 30.0f;    // cm - limits how hard a big push is corrected
const int   MAX_TURN_PWM  = 60;       // limits the heading correction
const float SPEED_FILTER  = 0.7f;     // 0..1, higher = smoother but slower speed

// Serial driving
const float DRIVE_SPEED   = 15.0f;    // cm/s for 'w' / 's'
const float TURN_SPEED    = 300.0f;   // counts/s of wheel difference for 'a' / 'd'

const uint16_t OUTER_PERIOD_MS = 20;  // 50 Hz

// ---------------------------------------------------------------------------
BOTGyro gyro;

// Encoder counts - written in interrupts, so 'volatile'.
volatile long encL = 0;
volatile long encR = 0;

// Inner loop state
float    angle       = 0.0f;    // fused tilt angle (deg)
float    integral    = 0.0f;
float    targetAngle = 0.0f;    // set by the outer loop
float    pitchRate   = 0.0f;
int      turnOutput  = 0;       // set by the heading loop
uint32_t lastUs      = 0;
bool     fallen      = false;

// Outer loop state
long     lastAvgCount = 0;
float    speedCms     = 0.0f;   // filtered forward speed (cm/s)
float    positionCm   = 0.0f;   // distance travelled since start (cm)
float    driveCmd     = 0.0f;   // requested speed from Serial (cm/s)
float    turnCmd      = 0.0f;   // requested turn from Serial (counts/s)
float    posTargetCm  = 0.0f;   // where the robot should be (cm)
float    headingTarget = 0.0f;  // wanted (left - right) count difference
uint32_t lastOuterMs  = 0;
uint32_t lastTelemetryMs = 0;

void isrLeft();
void isrRight();
void readEncoders(long &l, long &r);
void resetEncoders();
void outerLoop();
void handleSerial();
void setMotors(int output, int turn);
void stopMotors();
void drive(uint8_t en, uint8_t inA, uint8_t inB, int speed);

void setup() {
  Serial.begin(115200);

  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopMotors();

  // Most Hall encoders are open-collector: the pull-ups are needed.
  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeft,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRight, CHANGE);

  gyro.setODR(208.0f);            // faster loop for a snappier balance
  gyro.setFullScale(500);         // +/-500 dps is plenty for balancing
  gyro.setAccelFullScale(2);      // +/-2 g for tilt sensing

  if (!gyro.begin()) {
    Serial.println(F("IMU not found - check wiring."));
    while (1) { delay(10); }
  }

  Serial.println(F("Hold the robot UPRIGHT and STILL - calibrating..."));
  gyro.calibrate();

  // Seed the angle from the accelerometer so we don't start from a lurch.
  while (!gyro.update()) { ; }
  angle  = atan2(gyro.getAccelY(), gyro.getAccelZ()) * RAD_TO_DEG;
  lastUs = micros();

  resetEncoders();
  targetAngle = SETPOINT;
  lastOuterMs = millis();

  Serial.println(F("Balancing. Drive with w/a/s/d, stop with x."));
}

void loop() {
  handleSerial();

  // ---- OUTER loop: encoders -> target angle + heading (50 Hz) ----
  if (millis() - lastOuterMs >= OUTER_PERIOD_MS) {
    outerLoop();
  }

  // ---- INNER loop: one balance step per fresh IMU sample ----
  if (gyro.update()) {
    const uint32_t nowUs = micros();
    float dt = (nowUs - lastUs) * 1e-6f;
    lastUs = nowUs;
    if (dt <= 0 || dt > 0.05f) dt = 0.005f;   // guard against glitches

    // Tilt about the IMU X axis -> use Y and Z. If the angle moves the WRONG
    // way when you tip the robot forward/back, swap the axes or negate here.
    const float accelAngle = atan2(gyro.getAccelY(), gyro.getAccelZ()) * RAD_TO_DEG;
    pitchRate = gyro.getRawX();               // deg/s. Negate if sign disagrees.

    angle = ALPHA * (angle + pitchRate * dt) + (1.0f - ALPHA) * accelAngle;

    if (fallen) {
      // Wait until it is stood back up near upright, then start fresh here.
      if (fabs(angle - SETPOINT) < RESTART_ANGLE) {
        fallen = false;
        integral = 0.0f;
        resetEncoders();
      }
    } else if (fabs(angle - SETPOINT) > FALL_LIMIT) {
      fallen = true;
      stopMotors();
    } else {
      // ---- balance PID, aiming at the target from the outer loop ----
      const float error = angle - targetAngle;
      integral += error * dt;
      integral  = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

      float output = KP * error + KI * integral + KD * pitchRate;
      output = constrain(output, -MAX_PWM, MAX_PWM);
      setMotors((int)output, turnOutput);
    }
  }

  // ---- telemetry for tuning (~10 Hz, Serial Plotter format) ----
  if (millis() - lastTelemetryMs >= 100) {
    lastTelemetryMs = millis();
    long l, r;
    readEncoders(l, r);
    Serial.print(F("angle:"));    Serial.print(angle, 2);
    Serial.print(F(",target:"));  Serial.print(targetAngle, 2);
    Serial.print(F(",speed:"));   Serial.print(speedCms, 1);
    Serial.print(F(",pos:"));     Serial.print(positionCm, 1);
    Serial.print(F(",posL:"));    Serial.print(l * CM_PER_COUNT, 1);
    Serial.print(F(",posR:"));    Serial.println(r * CM_PER_COUNT, 1);
  }
}

// ---------------------------------------------------------------------------
//  Outer loop: speed + position -> target angle, wheel difference -> turn.
// ---------------------------------------------------------------------------
void outerLoop() {
  const uint32_t nowMs = millis();
  const float dt = (nowMs - lastOuterMs) * 1e-3f;
  lastOuterMs = nowMs;

  long l, r;
  readEncoders(l, r);
  const long avgCount = (l + r) / 2;

  // Speed (cm/s), low-pass filtered because encoder steps are coarse.
  const float rawSpeed = (avgCount - lastAvgCount) * CM_PER_COUNT / dt;
  lastAvgCount = avgCount;
  speedCms   = SPEED_FILTER * speedCms + (1.0f - SPEED_FILTER) * rawSpeed;
  positionCm = avgCount * CM_PER_COUNT;

  if (fallen) {                   // nothing to control while lying down
    targetAngle = SETPOINT;
    turnOutput  = 0;
    return;
  }

  // Driving moves the position target along at the requested speed.
  posTargetCm   += driveCmd * dt;
  headingTarget += turnCmd  * dt;

  const float speedError = speedCms - driveCmd;
  const float posError   = constrain(positionCm - posTargetCm,
                                     -MAX_POS_ERROR, MAX_POS_ERROR);

  // Rolling/ahead forward -> lean back (target goes the opposite way).
  const float lean = constrain(KS * speedError + KX * posError, -MAX_LEAN, MAX_LEAN);
  targetAngle = SETPOINT - lean;

  // Heading: keep (left - right) at the wanted difference.
  const float headingError = (float)(l - r) - headingTarget;
  turnOutput = constrain((int)(KT * headingError), -MAX_TURN_PWM, MAX_TURN_PWM);
}

// ---------------------------------------------------------------------------
//  Serial driving: w/s forward/back, a/d turn, x or space stop.
// ---------------------------------------------------------------------------
void handleSerial() {
  while (Serial.available()) {
    switch (Serial.read()) {
      case 'w': driveCmd =  DRIVE_SPEED; turnCmd = 0;           break;
      case 's': driveCmd = -DRIVE_SPEED; turnCmd = 0;           break;
      case 'a': driveCmd = 0;            turnCmd = -TURN_SPEED; break;
      case 'd': driveCmd = 0;            turnCmd =  TURN_SPEED; break;
      case 'x':
      case ' ':
        driveCmd = 0; turnCmd = 0;
        // Hold position where we are now, instead of rolling back.
        posTargetCm = positionCm;
        { long l, r; readEncoders(l, r); headingTarget = (float)(l - r); }
        break;
    }
  }
}

// ---------------------------------------------------------------------------
//  Encoders (x2 decoding on channel A).  If a wheel counts the wrong way,
//  flip ENC_L_SIGN / ENC_R_SIGN rather than editing these.
// ---------------------------------------------------------------------------
void isrLeft() {
  const bool a = digitalRead(ENC_L_A), b = digitalRead(ENC_L_B);
  encL += (a == b) ? ENC_L_SIGN : -ENC_L_SIGN;
}

void isrRight() {
  const bool a = digitalRead(ENC_R_A), b = digitalRead(ENC_R_B);
  encR += (a == b) ? ENC_R_SIGN : -ENC_R_SIGN;
}

// 'long' is 4 bytes on the Nano, so copy with interrupts off to avoid a torn read.
void readEncoders(long &l, long &r) {
  noInterrupts();
  l = encL;
  r = encR;
  interrupts();
}

void resetEncoders() {
  noInterrupts();
  encL = 0;
  encR = 0;
  interrupts();
  lastAvgCount  = 0;
  speedCms      = 0.0f;
  positionCm    = 0.0f;
  posTargetCm   = 0.0f;
  headingTarget = 0.0f;
  driveCmd      = 0.0f;
  turnCmd       = 0.0f;
  turnOutput    = 0;
  targetAngle   = SETPOINT;
}

// ---------------------------------------------------------------------------
//  Motors
// ---------------------------------------------------------------------------
// Apply a signed balance command plus a turn difference (-255..255).
void setMotors(int output, int turn) {
  int left  = constrain(output - turn, -MAX_PWM, MAX_PWM);
  int right = constrain(output + turn, -MAX_PWM, MAX_PWM);

  if (left  != 0 && abs(left)  < MOTOR_DEADBAND) left  = (left  > 0) ? MOTOR_DEADBAND : -MOTOR_DEADBAND;
  if (right != 0 && abs(right) < MOTOR_DEADBAND) right = (right > 0) ? MOTOR_DEADBAND : -MOTOR_DEADBAND;

  drive(ENA, IN1, IN2, left  * MOTOR_L_SIGN);
  drive(ENB, IN3, IN4, right * MOTOR_R_SIGN);
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

// One H-bridge channel: sign sets direction, magnitude sets PWM.
void drive(uint8_t en, uint8_t inA, uint8_t inB, int speed) {
  const bool forward = (speed >= 0);
  const int  pwm = constrain(abs(speed), 0, MAX_PWM);
  digitalWrite(inA, forward ? HIGH : LOW);
  digitalWrite(inB, forward ? LOW  : HIGH);
  analogWrite(en, pwm);
}

/*
 * ============================================================================
 *  TUNING ORDER
 * ============================================================================
 *  0. CHECK DIRECTIONS FIRST (wheels off the ground or robot lying down):
 *     - Tip the robot forward: 'angle' should go POSITIVE, and the wheels
 *       should spin to drive forward (under the fall). Fix with the angle
 *       axes/sign and MOTOR_x_SIGN.
 *     - Roll the robot forward by hand: 'posL' and 'posR' should BOTH go UP.
 *       Fix with ENC_L_SIGN / ENC_R_SIGN.
 *     - Roll it exactly one wheel turn: posL/posR should rise by about
 *       PI x WHEEL_DIAMETER_CM. If not, fix COUNTS_PER_REV.
 *
 *  1. BALANCE ONLY: set KS = KX = KT = 0. It now behaves like the
 *     SelfBalancingRobot example. Tune KP, KD, KI until it stands, even if it
 *     drifts. Set SETPOINT to the angle where it balances by hand.
 *
 *  2. SPEED: raise KS from 0 in small steps (0.02 at a time). Drift slows down
 *     and stops. Too much -> it rocks back and forth slowly.
 *
 *  3. POSITION: raise KX from 0 (0.02 at a time). Push it gently - it should
 *     roll back to where it started. Too much -> slow back-and-forth swings.
 *     If it swings, add a little more KS (damping) before lowering KX.
 *
 *  4. HEADING: raise KT until it stops slowly turning. Too much -> it wiggles
 *     left/right.
 *
 *  5. With the outer loop working you can often lower KI a lot (even to 0).
 *
 *  Watch 'angle' and 'target' together in the Serial Plotter: when the outer
 *  loop is right, 'target' makes small, smooth moves and the robot stays put.
 * ============================================================================
 */
