/*
 * BOTGyro - SelfBalancingESP32
 * ============================================================================
 *  Self-balancing robot with WHEEL ENCODERS on an ESP32 Dev Module and a
 *  TB6612FNG motor driver. Same control as the SelfBalancingEncoders example:
 *
 *    INNER loop - BALANCE (every IMU sample, ~208 Hz)
 *      Complementary filter -> tilt angle, PID drives the wheels to hold it
 *      at TARGET ANGLE.
 *    OUTER loop - POSITION / SPEED (every 20 ms, 50 Hz)
 *      Encoders give speed and distance; the target angle is nudged so the
 *      robot stops drifting and returns to its spot after a push.
 *      targetAngle = SETPOINT - (KS * speedError + KX * positionError)
 *    HEADING loop (50 Hz)
 *      Left/right count difference -> small motor difference, so it drives
 *      straight.
 *
 *  ESP32 IS A 3.3 V BOARD.  Power the IMU AND THE ENCODERS from 3V3, not 5V,
 *  or the encoder signals (C1/C2) can be 5 V and damage the ESP32 pins.
 *
 *  WIRING
 *    IMU (ASM330LHH):  SDA -> GPIO21   SCL -> GPIO22   VDD -> 3V3   GND -> GND
 *
 *    TB6612FNG:
 *      PWMA -> GPIO25    AIN1 -> GPIO26    AIN2 -> GPIO27     (left motor)
 *      PWMB -> GPIO32    BIN1 -> GPIO33    BIN2 -> GPIO13     (right motor)
 *      STBY -> GPIO4     (MUST be HIGH or the driver stays off)
 *      VCC  -> 3V3       (driver logic)
 *      VM   -> motor battery +   (check your motor voltage, TB6612 max 13.5 V)
 *      GND  -> GND       (battery -, ESP32 GND and driver GND all joined)
 *      AO1 / AO2 -> left  motor M1 / M2
 *      BO1 / BO2 -> right motor M1 / M2
 *
 *    Encoders (each motor: M1 GND C1 C2 VCC M2):
 *      Left : C1 -> GPIO18   C2 -> GPIO19   VCC -> 3V3   GND -> GND
 *      Right: C1 -> GPIO23   C2 -> GPIO17   VCC -> 3V3   GND -> GND
 *
 *    Pins avoided on purpose: 0, 2, 5, 12, 15 (boot strapping pins),
 *    6-11 (flash), 34-39 (input only, no internal pull-ups), 1/3 (USB Serial).
 *
 *  SERIAL DRIVING (115200 baud, send one character):
 *      w = forward   s = backward   a = turn left   d = turn right
 *      x or space = stop
 *
 *  >>> A STARTING FRAMEWORK - every value below must be tuned for YOUR robot.
 *  >>> Follow the TUNING ORDER at the bottom of this file.
 *
 *  Board: "ESP32 Dev Module" (esp32 core 2.x or 3.x). No extra libraries.
 * ============================================================================
 */

#include <BOTGyro.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <ArduinoOTA.h>
#include <Preferences.h>

// ---------------------------------------------------------------------------
//  Automatic setpoint: while the robot stands still, the position/speed loops
//  have to lean it a little if SETPOINT is not its true balance angle. That lean
//  is used to slowly correct SETPOINT, and the result is kept in flash so the
//  next start-up begins from it. Live: "AS 0" / "AS 1" (off / on).
// ---------------------------------------------------------------------------
Preferences prefs;
bool     autoSetpoint   = true;
const float AUTO_SP_TAU = 15.0f;    // s - how slowly SETPOINT follows (higher = calmer)
const float SP_LIMIT    = 15.0f;    // SETPOINT is kept within +/- this
const float HAND_START_ANGLE = 15.0f;  // held still this close to upright -> start, and use that angle
float    spSaved = 999.0f;          // last value written to flash
uint32_t spSaveMs = 0, handStillMs = 0;

// ---------------------------------------------------------------------------
//  Wi-Fi: OTA uploads + wireless telemetry/commands (UDP port 4210).
//  Put your Wi-Fi name/password in secrets.h (same folder). Without it, or if
//  the Wi-Fi can't be reached, the robot still balances - just USB only.
// ---------------------------------------------------------------------------
#if __has_include("secrets.h")
#include "secrets.h"
#endif
#ifndef WIFI_SSID
#define WIFI_SSID ""
#endif
#ifndef WIFI_PASS
#define WIFI_PASS ""
#endif
#ifndef OTA_PASS
#define OTA_PASS ""
#endif
#ifndef WIFI_SSID2                    // optional backup network, tried when the first one is gone
#define WIFI_SSID2 ""
#endif
#ifndef WIFI_PASS2
#define WIFI_PASS2 ""
#endif
const char*    NET_HOSTNAME = "balancebot";   // OTA / mDNS name: balancebot.local
const uint16_t NET_PORT     = 4210;           // UDP telemetry + commands

WiFiUDP   udp;
IPAddress peerIp;                // the PC that last sent us a command
uint16_t  peerPort = 0;
bool      netStarted = false;
bool      wifiUp = false;           // connected right now (to print changes once)
uint8_t   wifiNet = 0;              // 0 = WIFI_SSID, 1 = WIFI_SSID2
uint32_t  wifiTryMs = 0;            // when the current connection attempt started
void wifiBegin(uint8_t n);
bool      otaActive  = false;    // motors are held off during an OTA upload
bool      motorsEnabled = true;  // "M 0" = motors off (e.g. to find SETPOINT by hand)
char      udpIn[96];
int       udpLen = 0, udpPos = 0;

// Everything printed goes to USB Serial AND (line by line) to the PC over UDP.
// UDP never blocks the balance loop - a lost packet just means a lost line.
class LinkPrint : public Print {
 public:
  size_t write(uint8_t c) override {
    Serial.write(c);
    if (len < sizeof(buf)) buf[len++] = c;
    if (c == '\n' || len == sizeof(buf)) flushLine();
    return 1;
  }
 private:
  void flushLine() {
    if (len && peerPort && WiFi.status() == WL_CONNECTED) {
      udp.beginPacket(peerIp, peerPort);
      udp.write(buf, len);
      udp.endPacket();
    }
    len = 0;
  }
  uint8_t buf[200];
  size_t  len = 0;
};
LinkPrint Out;

// ---------------------------------------------------------------------------
//  TB6612FNG pins
// ---------------------------------------------------------------------------
const uint8_t PWMA = 25, AIN1 = 26, AIN2 = 27;   // left  motor
const uint8_t PWMB = 32, BIN1 = 33, BIN2 = 13;   // right motor
const uint8_t STBY = 4;

// If a wheel spins the wrong way, flip its sign here (or swap M1/M2).
const int MOTOR_L_SIGN = +1;
const int MOTOR_R_SIGN = -1;   // right motor is mirrored (checked with DirectionCheck)

const uint32_t PWM_FREQ = 20000;   // 20 kHz: silent, well within TB6612 limits
const uint8_t  PWM_BITS = 8;       // duty 0..255

// ---------------------------------------------------------------------------
//  Encoder pins (any ESP32 GPIO can take an interrupt)
// ---------------------------------------------------------------------------
const uint8_t ENC_L_A = 18, ENC_L_B = 19;   // left  C1, C2
const uint8_t ENC_R_A = 23, ENC_R_B = 17;   // right C1, C2

// Each wheel's count must go UP when the robot rolls FORWARD.
// The two motors face opposite ways, so one of these is usually -1.
const int ENC_L_SIGN = +1;   // re-measured after soldering (C1/C2 swapped)
const int ENC_R_SIGN = +1;   // re-measured after soldering (C1/C2 swapped)

// Counts for ONE full WHEEL turn, as counted by this sketch (x2 decoding:
// both edges of C1) = 2 x encoder pulses per motor turn x gear ratio.
// Check it: lay the robot down, turn one wheel exactly once by hand and
// watch 'posL' / 'posR' - they should rise by PI x WHEEL_DIAMETER_CM.
const float COUNTS_PER_REV    = 716.0f;   // measured: one wheel turn by hand (2026-11-29)
const float WHEEL_DIAMETER_CM = 4.7f;   // 47 mm wheels (measured 2026-12-04)
const float CM_PER_COUNT      = (PI * WHEEL_DIAMETER_CM) / COUNTS_PER_REV;
const float TRACK_CM          = 16.0f;  // distance between the wheel centres (160 mm)

// ---------------------------------------------------------------------------
//  INNER loop (balance) tuning
// ---------------------------------------------------------------------------
float SETPOINT = -3.5f;         // deg - found by the robot itself: no creep at -3.5 (2026-11-30, battery on top). Creeps backward -> raise it, forward -> lower it.

float KP = 22.0f;   // 17 made the buzz worse   // was 22 - fast buzzy shake (2026-11-29)               // proportional : stiffness
float KI = 120.0f;              // integral     : kills lean (can often be lowered
                                //                once the outer loop is working)
float KD = 0.35f;  // 0.9 buzzed, 0.45 ok; 2026-12-04 sweep: 0.35 = 25% less buzz, peaks 6->4; 0.55 = 7x buzz

const float ALPHA          = 0.99f;   // complementary filter (0.99 suits 208 Hz)
// Low-pass filter on the gyro rate used by the KD term only. Removes fast
// motor vibration (the "buzz") but keeps the slower real tipping motion.
// Lower = smoother but more delay (too low -> slow rocking). 0 = filter off.
const float RATE_FILTER_HZ = 0.0f;    // 25 Hz tried: no buzz improvement, more wobble -> off
const float FALL_LIMIT     = 45.0f;   // deg from SETPOINT -> "fallen", cut motors
const float RESTART_ANGLE  = 5.0f;    // stand it up within this many deg to restart
const float INTEGRAL_LIMIT = 1.0f;    // anti-windup clamp on the integral
int         MOTOR_DEADBAND = 0;       // min PWM to overcome stiction (try 10-40). Live: "DB 15"
const int   MAX_PWM        = 255;

// ---------------------------------------------------------------------------
//  OUTER loop (encoders) tuning.  Start with KS = KX = KT = 0 (see bottom).
// ---------------------------------------------------------------------------
float KS = 0.28f;  // deg of lean per cm/s of speed error - tuned over Wi-Fi 2026-11-30 (overshoot 0.5 cm)
float KX = 0.06f;  // deg of lean per cm of position error - tuned over Wi-Fi 2026-11-30
float KT = 1.5f;   // heading loop on (run 6)                // PWM per count of left/right difference (heading)

const float MAX_LEAN      = 6.0f;     // outer loop may move the target by +/- this
const float MAX_POS_ERROR = 30.0f;    // cm - limits how hard a big push is corrected
const int   MAX_TURN_PWM  = 60;       // limits the heading correction
float       TK            = 0.95f;    // (tuned 2026-12-04: 90/180/360 within 1%) turn scale for TR: wheels scrub, so the body turns more than the wheels say (TK command, saved in flash)
float       YX            = -0.035f;  // (tuned 2026-12-04) yaw->pitch gyro cross-coupling correction (YX command, saved in flash)
float       TB            = 0.0f;     // turn balance: >0 gives the LEFT motor more of the turn PWM (TB command, saved in flash)
float       TF            = 0.08f;    // turn feed-forward: PWM per count/s of turn rate (300 counts/s -> 24 PWM)
const float SPEED_FILTER  = 0.7f;     // 0..1, higher = smoother but slower speed

// Serial driving
float       DRIVE_SPEED   = 15.0f;    // cm/s for 'w' / 's'. Live: "VS 20"
float       TURN_SPEED    = 300.0f;   // counts/s of wheel difference for 'a' / 'd'. Live: "VT 30" (deg/s)
const float CURVE_TURN    = 0.6f;     // turn rate while also driving (curves), as a fraction of TURN_SPEED

const uint16_t OUTER_PERIOD_MS = 20;  // 50 Hz

// ---------------------------------------------------------------------------
BOTGyro gyro;   // uses Wire on the ESP32 defaults: SDA=21, SCL=22
bool     biasTracking = false;   // BOTGyro 2.2 bias tracking ("BT" command, saved in flash)
uint32_t imuSaveMs    = 0;

// Allan-variance logging ("AV 1" / "AV 0"): every raw gyro sample goes to the
// PC over UDP, 20 per packet: "AV <seq> <micros> <temp x100> x,y,z;x,y,z;..."
// with rates in units of 0.0001 dps. Needs the motors off (M 0).
// "AV 2" sends the same packets over the USB cable instead (no Wi-Fi losses);
// the 10 Hz telemetry lines pause meanwhile to leave room on the serial link.
bool     allanOn = false, allanBtWas = false, avSerial = false;
uint32_t avSeq = 0;
uint8_t  avN = 0;
int      avLen = 0;
char     avPkt[720];

void allanSample() {
  if (avN == 0)
    avLen = snprintf(avPkt, sizeof(avPkt), "AV %lu %lu %d ", (unsigned long)avSeq,
                     (unsigned long)micros(), (int)lroundf(gyro.getTemperature() * 100.0f));
  avLen += snprintf(avPkt + avLen, sizeof(avPkt) - avLen, "%ld,%ld,%ld;",
                    lroundf(gyro.getRawX() * 10000.0f), lroundf(gyro.getRawY() * 10000.0f),
                    lroundf(gyro.getRawZ() * 10000.0f));
  if (++avN >= 20) {
    avPkt[avLen++] = '\n';
    if (avSerial) {
      Serial.write((const uint8_t*)avPkt, avLen);
    } else if (peerPort && WiFi.status() == WL_CONNECTED) {
      udp.beginPacket(peerIp, peerPort);
      udp.write((const uint8_t*)avPkt, avLen);
      udp.endPacket();
    }
    ++avSeq;
    avN = 0;
  }
}

// Keep what BOTGyro has learned (mount tilt, temperature coefficients) in flash.
void saveImuCal() {
  const BOTGyroCalibration cal = gyro.getCalibration();
  prefs.putBytes("imucal", &cal, sizeof(cal));
}

// Encoder counts - written in interrupts.
volatile long encL = 0;
volatile long encR = 0;
portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;

// Inner loop state
float    angle       = 0.0f;    // fused tilt angle (deg)
float    integral    = 0.0f;
float    targetAngle = 0.0f;    // set by the outer loop
float    pitchRate   = 0.0f;
float    rateForD    = 0.0f;    // filtered pitch rate, used by the KD term
int      turnOutput  = 0;       // set by the heading loop
uint32_t lastUs      = 0;
bool     fallen      = false;

// Outer loop state
long     lastAvgCount  = 0;
float    speedCms      = 0.0f;  // filtered forward speed (cm/s)
float    positionCm    = 0.0f;  // distance travelled since start (cm)
float    driveCmd      = 0.0f;  // requested speed from Serial (cm/s)
float    turnCmd       = 0.0f;  // requested turn from Serial (counts/s)
float    posTargetCm   = 0.0f;  // where the robot should be (cm)
float    headingTarget = 0.0f;  // wanted (left - right) count difference
uint32_t lastOuterMs   = 0;
uint32_t lastTelemetryMs = 0;

// Buzz meter (see loop) and live tuning
float    lastOutput = 0.0f, buzzSum = 0.0f, outSum = 0.0f, outSigned = 0.0f;
float    FF = 1.5f;                // driving feed-forward: PWM per cm/s of drive speed

// Self-righting ("UP", "AU 1") and stuck guard
float       CATCH_ANGLE = 10.0f;   // within this of SETPOINT the balance loop takes over. Live: "UC 12"
const float STUCK_ANGLE = 20.0f;   // leaning more than this for 1 s while balancing = stuck
const uint8_t MAX_KICKS = 3;       // auto mode: tries in a row before giving up
int      kickPwm = 255;            // "UP <pwm>"
uint32_t kickMs  = 400;            // "UT <ms>"
bool     kickActive = false, autoUp = false;
int      kickDir = 0;
uint8_t  kickAttempts = 0;
uint32_t kickStartMs = 0, lyingSinceMs = 0, leanOkMs = 0;
void startKick();
float    moveRemainingCm = 0.0f;   // set by "MV <cm>"
float    turnRemainingCounts = 0.0f; // set by "TR <deg>" (in left-right count difference)

// Odometry (map position). "OZ 0" sets it back to (0,0) facing +y.
float    odoX = 0.0f, odoY = 0.0f, odoTh = 0.0f;   // cm, cm, rad (clockwise from +y)
float    odoThEnc = 0.0f;                          // heading from the wheels only (rad), for comparison
float    gyroYawDeg = 0.0f, yawZeroDeg = 0.0f;     // integrated gyro yaw, deg (clockwise +)
float    gyroYawSign = -1.0f;                      // IMU Z is up -> clockwise turn = negative rate. Live: "YS 1"
bool     useGyroHeading = true;                    // live: "OG 0" = wheels, "OG 1" = gyro
float    gyroZBias = 0.0f;                         // leftover gyro Z offset (deg/s), re-learned when not turning
float    prevGyroYawDeg = 0.0f;                    // gyro yaw at the previous odometry step
// Gyro yaw scale. Test 2026-12-04: a turn the gyro measured as 360 deg was really
// ~352 deg (stopped 5-10 deg short), so the gyro reads ~2% high. Live: "YK 0.98".
float    gyroYawScale = 0.98f;
float    encYawRate = 0.0f;                        // wheel-based turn rate (deg/s), from the outer loop
long     odoPrevL = 0, odoPrevR = 0;
uint32_t buzzN = 0;
void printGains();
void handleTuneLine(char* line);

void isrLeft();
void isrRight();
void readEncoders(long &l, long &r);
void resetEncoders();
void outerLoop();
void handleSerial();
void setupPwm(uint8_t pin, uint8_t channel);
void writePwm(uint8_t pin, uint8_t channel, int duty);
void setMotors(int output, int turn);
void stopMotors();
void drive(uint8_t pwmPin, uint8_t channel, uint8_t in1, uint8_t in2, int speed);

// ---------------------------------------------------------------------------
//  Wi-Fi / OTA / UDP
// ---------------------------------------------------------------------------
void startWiFi() {
  if (strlen(WIFI_SSID) == 0) {
    Out.println(F("#wifi: no secrets.h / WIFI_SSID - USB only"));
    return;
  }
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(NET_HOSTNAME);
  WiFi.setSleep(false);              // no power-save naps: steadier timing
  wifiBegin(0);
}

// Start connecting to network 0 (WIFI_SSID) or 1 (WIFI_SSID2). Returns at once.
void wifiBegin(uint8_t n) {
  wifiNet = (n == 1 && strlen(WIFI_SSID2) > 0) ? 1 : 0;
  const char* ssid = wifiNet ? WIFI_SSID2 : WIFI_SSID;
  WiFi.begin(ssid, wifiNet ? WIFI_PASS2 : WIFI_PASS);   // connects in the background
  wifiTryMs = millis();
  Out.printf("#wifi: connecting to '%s'...\n", ssid);
}

// Called every loop. Never blocks.
void netService() {
  if (strlen(WIFI_SSID) == 0) return;
  if (WiFi.status() != WL_CONNECTED) {
    // Not connected for 20 s (never joined, or the network went away):
    // try the other network, so the robot follows whichever one is up.
    if (wifiUp) { wifiUp = false; wifiTryMs = millis(); Out.println(F("#wifi: connection lost")); }
    if (millis() - wifiTryMs > 20000) {
      WiFi.disconnect();
      wifiBegin(wifiNet == 0 ? 1 : 0);
    }
    return;
  }
  if (!wifiUp) {
    wifiUp = true;
    if (netStarted) Out.printf("#wifi: connected to '%s', IP %s\n", WiFi.SSID().c_str(),
                               WiFi.localIP().toString().c_str());
  }
  if (!netStarted) {
    netStarted = true;
    udp.begin(NET_PORT);
    ArduinoOTA.setHostname(NET_HOSTNAME);
    if (strlen(OTA_PASS) > 0) ArduinoOTA.setPassword(OTA_PASS);
    ArduinoOTA.onStart([]() {
      otaActive = true;              // stop the motors - catch the robot!
      stopMotors();
      Out.println(F("#ota: update starting - motors OFF"));
    });
    ArduinoOTA.onError([](ota_error_t e) {
      otaActive = false;
      Out.printf("#ota: error %u\n", (unsigned)e);
    });
    ArduinoOTA.begin();
    Out.printf("#wifi: connected to '%s', IP %s  (OTA name %s, UDP port %u)\n", WiFi.SSID().c_str(),
               WiFi.localIP().toString().c_str(), NET_HOSTNAME, NET_PORT);
  }
  ArduinoOTA.handle();

  // Incoming command packet -> remember the sender, queue the text for handleSerial().
  if (udpPos >= udpLen) {
    const int n = udp.parsePacket();
    if (n > 0) {
      peerIp = udp.remoteIP();
      peerPort = udp.remotePort();
      udpLen = udp.read(udpIn, sizeof(udpIn) - 1);
      if (udpLen < 0) udpLen = 0;
      if (udpLen > 0 && udpIn[udpLen - 1] != '\n' && udpLen < (int)sizeof(udpIn) - 1) udpIn[udpLen++] = '\n';
      udpPos = 0;
    }
  }
}

// Start one self-righting kick toward the side the robot is leaning.
void startKick() {
  const float off = angle - SETPOINT;
  kickDir = (off > 0) ? 1 : -1;          // leaning forward -> wheels forward, under the body
  kickActive = true;
  kickStartMs = millis();
  Out.printf("#up: kick %s at %.1f deg (pwm %d, %lu ms)\n", kickDir > 0 ? "forward" : "backward",
             off, kickPwm, (unsigned long)kickMs);
}

void setup() {
  Serial.setTxBufferSize(2048);    // room for a whole Allan packet without blocking the loop
  Serial.begin(115200);
  startWiFi();

  // Start from the last setpoint the robot found for itself (kept in flash).
  prefs.begin("balance", false);
  if (prefs.isKey("sp")) {
    SETPOINT = constrain(prefs.getFloat("sp", SETPOINT), -SP_LIMIT, SP_LIMIT);
    Out.printf("#sp: loaded %.2f deg from flash\n", SETPOINT);
  }
  spSaved = SETPOINT;
  if (prefs.isKey("yk")) gyroYawScale = constrain(prefs.getFloat("yk", gyroYawScale), 0.8f, 1.2f);
  if (prefs.isKey("tk")) TK = constrain(prefs.getFloat("tk", TK), 0.7f, 1.3f);
  if (prefs.isKey("yx")) YX = constrain(prefs.getFloat("yx", YX), -0.2f, 0.2f);
  if (prefs.isKey("tb")) TB = constrain(prefs.getFloat("tb", TB), -0.6f, 0.6f);

  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  setupPwm(PWMA, 0);
  setupPwm(PWMB, 1);
  stopMotors();
  digitalWrite(STBY, HIGH);       // wake the TB6612

  // Pull-ups in case the encoder outputs are open-collector.
  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeft,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRight, CHANGE);

  gyro.setODR(208.0f);            // faster loop for a snappier balance
  gyro.setFullScale(500);         // +/-500 dps is plenty for balancing
  gyro.setAccelFullScale(2);      // +/-2 g for tilt sensing

  if (!gyro.begin()) {
    Out.println(F("IMU not found - check wiring (SDA=21, SCL=22, 3V3)."));
    while (1) { delay(10); }
  }

  // Saved IMU calibration (BOTGyro 2.2): mounting tilt + learned temperature
  // coefficients. The gyro bias itself is re-measured below as before.
  {
    BOTGyroCalibration cal;
    if (prefs.getBytes("imucal", &cal, sizeof(cal)) == sizeof(cal) && gyro.setCalibration(cal))
      Out.printf("#imu: loaded mount roll %.2f deg, temp coeff %.4f %.4f %.4f dps/C\n",
                 gyro.getMountRoll(), gyro.getTempCoeffX(), gyro.getTempCoeffY(), gyro.getTempCoeffZ());
  }
  biasTracking = prefs.getBool("bt", false);
  gyro.enableBiasTracking(biasTracking);

  Out.println(F("Hold the robot UPRIGHT and STILL - calibrating..."));
  gyro.calibrate();

  // Seed the angle from the accelerometer so we don't start from a lurch.
  while (!gyro.update()) { ; }
  angle  = atan2(gyro.getAccelY(), gyro.getAccelZ()) * RAD_TO_DEG;
  lastUs = micros();

  resetEncoders();
  targetAngle = SETPOINT;
  lastOuterMs = millis();

  // Startup safety: begin as "fallen", so the motors stay OFF until the robot
  // is stood upright (within RESTART_ANGLE of SETPOINT). After a restart or an
  // OTA upload it then can't spin its wheels while lying at an angle.
  fallen = true;
  Out.println(F("Ready. Stand the robot upright to start balancing. Drive with w/a/s/d, stop with x."));
}

void loop() {
  // Keep the self-found setpoint in flash (at most once a minute, only if it moved).
  if (millis() - spSaveMs > 60000 && fabs(SETPOINT - spSaved) > 0.2f && !fallen) {
    spSaveMs = millis();
    prefs.putFloat("sp", SETPOINT);
    spSaved = SETPOINT;
    Out.printf("#sp: saved %.2f deg\n", SETPOINT);
  }
  // Bias tracking learns temperature coefficients slowly - keep them (every 10 min).
  if (biasTracking && millis() - imuSaveMs > 600000UL) {
    imuSaveMs = millis();
    saveImuCal();
  }
  netService();
  handleSerial();

  // ---- OUTER loop: encoders -> target angle + heading (50 Hz) ----
  if (millis() - lastOuterMs >= OUTER_PERIOD_MS) {
    outerLoop();
  }

  // ---- INNER loop: one balance step per fresh IMU sample ----
  if (gyro.update()) {
    if (allanOn) allanSample();
    const uint32_t nowUs = micros();
    float dt = (nowUs - lastUs) * 1e-6f;
    lastUs = nowUs;
    if (dt <= 0 || dt > 0.05f) dt = 0.005f;   // guard against glitches

    // Tilt about the IMU X axis -> use Y and Z. If the angle moves the WRONG
    // way when you tip the robot forward/back, swap the axes or negate here.
    const float accelAngle = atan2(gyro.getAccelY(), gyro.getAccelZ()) * RAD_TO_DEG;
    pitchRate = gyro.getRawX();               // deg/s. Negate if sign disagrees.
    {
      // Heading for the map from the gyro (deg, clockwise +). The gyro's zero point
      // drifts slowly as it warms up, so whenever the robot is clearly NOT turning
      // (no turn command, wheels show no rotation) re-learn that zero point.
      const float rawZ = gyro.getRawZ();
      const bool notTurning = turnCmd == 0 && turnRemainingCounts == 0 && fabs(encYawRate) < 1.0f &&
                              !kickActive && (fallen ? fabs(pitchRate) < 2.0f : true);
      if (notTurning) gyroZBias += 0.002f * (rawZ - gyroZBias);   // ~2.4 s time constant at 208 Hz
      gyroYawDeg += gyroYawSign * (rawZ - gyroZBias) * dt * gyroYawScale;
      // IMU not perfectly level sideways -> part of the turn rate shows up as tilt rate.
      // Remove it, or the robot thinks it tips during turns and rolls off its spot.
      pitchRate -= YX * (rawZ - gyroZBias);
    }

    angle = ALPHA * (angle + pitchRate * dt) + (1.0f - ALPHA) * accelAngle;

    // Filtered rate for the D term (the angle above still uses the raw rate).
    if (RATE_FILTER_HZ > 0) {
      const float k = 1.0f - expf(-2.0f * PI * RATE_FILTER_HZ * dt);
      rateForD += k * (pitchRate - rateForD);
    } else {
      rateForD = pitchRate;
    }

    if (fabs(pitchRate) > 3.0f || !fallen) handStillMs = millis();   // for the "held still" start

    if (!motorsEnabled || otaActive) {
      // Motors off ("M 0" or during OTA) - keep measuring the angle only.
      stopMotors();
      integral = 0.0f;
    } else if (fallen) {
      const float off = angle - SETPOINT;
      if (kickActive) {
        // ---- self-righting kick: full power toward the lean ----
        if (fabs(off) < CATCH_ANGLE) {               // swung up far enough: balance takes over
          kickActive = false; fallen = false; integral = 0.0f; kickAttempts = 0;
          resetEncoders();
          Out.printf("#up: caught at %.1f deg - balancing\n", off);
        } else if (millis() - kickStartMs > kickMs) {
          kickActive = false; stopMotors();
          Out.printf("#up: failed, still at %.1f deg\n", off);
        } else {
          setMotors(kickDir * kickPwm, 0);
        }
      } else if (fabs(off) < RESTART_ANGLE) {
        // Stood back up near upright (by hand): start fresh here.
        fallen = false;
        integral = 0.0f;
        kickAttempts = 0;
        resetEncoders();
      } else if (fabs(off) < HAND_START_ANGLE && fabs(pitchRate) < 3.0f && millis() - handStillMs > 1500) {
        // Held still, upright-ish but away from the stored SETPOINT (e.g. after moving
        // the battery): take this angle as the new starting SETPOINT; auto-setpoint refines it.
        SETPOINT = angle;
        fallen = false;
        integral = 0.0f;
        kickAttempts = 0;
        resetEncoders();
        Out.printf("#sp: started at %.2f deg (held upright) - fine-tuning automatically\n", SETPOINT);
      } else if (autoUp && kickAttempts < MAX_KICKS && fabs(off) < FALL_LIMIT + 30.0f) {
        // Auto stand-up: lying still for a moment -> try a kick.
        if (fabs(pitchRate) > 5.0f) lyingSinceMs = millis();
        else if (millis() - lyingSinceMs > 1500) { ++kickAttempts; startKick(); }
      }
    } else if (fabs(angle - SETPOINT) > FALL_LIMIT) {
      fallen = true;
      stopMotors();
      lyingSinceMs = millis();
    } else if (fabs(angle - SETPOINT) > STUCK_ANGLE && millis() - leanOkMs > 1000) {
      // Leaning far for over a second (e.g. resting on something): stop pushing.
      fallen = true;
      stopMotors();
      lyingSinceMs = millis();
      Out.println(F("#stuck: leaning >20 deg for 1 s - motors off"));
    } else {
      if (fabs(angle - SETPOINT) <= STUCK_ANGLE) leanOkMs = millis();
      // ---- balance PID, aiming at the target from the outer loop ----
      const float error = angle - targetAngle;
      integral += error * dt;
      integral  = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

      float output = KP * error + KI * integral + KD * rateForD;
      // Driving: push the wheels directly too, not only by leaning.
      output += FF * driveCmd;
      output = constrain(output, -MAX_PWM, MAX_PWM);
      outSigned += output;
      setMotors((int)output, turnOutput);

      // Buzz meter: how much the motor command jumps from one sample to the
      // next (fast back-and-forth = buzz). Averaged per telemetry line.
      buzzSum += fabs(output - lastOutput);
      outSum  += fabs(output);
      ++buzzN;
      lastOutput = output;
    }
  }

  // ---- telemetry for tuning (~10 Hz, Serial Plotter format) ----
  if (millis() - lastTelemetryMs >= 100 && !(allanOn && avSerial)) {
    lastTelemetryMs = millis();
    long l, r;
    readEncoders(l, r);
    Out.print(F("angle:"));    Out.print(angle, 2);
    Out.print(F(",target:"));  Out.print(targetAngle, 2);
    Out.print(F(",speed:"));   Out.print(speedCms, 1);
    Out.print(F(",pos:"));     Out.print(positionCm, 1);
    Out.print(F(",posL:"));    Out.print(l * CM_PER_COUNT, 1);
    Out.print(F(",posR:"));    Out.print(r * CM_PER_COUNT, 1);
    Out.print(F(",out:"));     Out.print(buzzN ? outSum / buzzN : 0.0f, 1);
    Out.print(F(",buzz:"));    Out.print(buzzN ? buzzSum / buzzN : 0.0f, 2);
    Out.print(F(",fallen:"));  Out.print(fallen ? 1 : 0);
    Out.print(F(",push:"));    Out.print(buzzN ? outSigned / buzzN : 0.0f, 1);   // net motor push (+ = forward)
    Out.print(F(",hdg:"));     Out.print((l - r) * CM_PER_COUNT / TRACK_CM * RAD_TO_DEG, 1);   // heading, deg (+ = right)
    Out.print(F(",ox:"));      Out.print(odoX, 1);                    // map position, cm
    Out.print(F(",oy:"));      Out.print(odoY, 1);
    Out.print(F(",oth:"));     Out.print(odoTh * RAD_TO_DEG, 1);      // map heading, deg clockwise from +y
    Out.print(F(",eth:"));     Out.print(odoThEnc * RAD_TO_DEG, 1);   // same, from the wheels only
    Out.print(F(",sp:"));      Out.println(SETPOINT, 2);              // current (self-adjusting) setpoint
    buzzSum = outSum = outSigned = 0.0f;
    buzzN = 0;
  }
}

// ---------------------------------------------------------------------------
//  Live tuning over Serial - no upload, no restart. Send a line like:
//     KP 22      KI 120     KD 0.45    KS 0.03    KX 0.05    KT 1.5    SP 1.5
//  or "?" to print the current values.
// ---------------------------------------------------------------------------
void printGains() {
  // Why did it last restart? BROWNOUT = supply voltage dipped (motor current).
  const char* why = "other";
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  why = "power-on";  break;
    case ESP_RST_SW:       why = "software/OTA"; break;
    case ESP_RST_PANIC:    why = "crash";     break;
    case ESP_RST_BROWNOUT: why = "BROWNOUT (supply voltage dipped)"; break;
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      why = "watchdog";  break;
    default: break;
  }
  Out.printf("#build %s %s  uptime %lu s  last reset: %s\n", __DATE__, __TIME__, millis() / 1000UL, why);
  Out.printf("#imu BOTGyro %s  temp %.1f C  rate %u Hz  bias %.3f %.3f %.3f dps\n", BOTGYRO_VERSION, gyro.getTemperature(), gyro.getSampleRate(), gyro.getBiasX(), gyro.getBiasY(), gyro.getBiasZ());
  Out.printf("#imu mount roll %.2f deg  YX %.4f  tracking %s  still %d  temp coeff %.4f %.4f %.4f dps/C\n",
             gyro.getMountRoll(), YX, biasTracking ? "ON" : "OFF", gyro.isStill() ? 1 : 0,
             gyro.getTempCoeffX(), gyro.getTempCoeffY(), gyro.getTempCoeffZ());
  Out.printf("#gains KP=%.3f KI=%.3f KD=%.3f KS=%.3f KX=%.3f KT=%.3f SP=%.3f FF=%.3f\n",
                KP, KI, KD, KS, KX, KT, SETPOINT, FF);
}

void handleTuneLine(char* line) {
  char name[4] = {0};
  float value = 0;
  if (line[0] == '?') { printGains(); return; }
  if (sscanf(line, "%3s %f", name, &value) != 2 && sscanf(line, "%2s=%f", name, &value) != 2) {
    Out.printf("#error: can't read '%s' (use e.g. KD 0.45)\n", line);
    return;
  }
  if (!strcmp(name, "UP")) {                 // self-righting kick: "UP" uses kickPwm, "UP 200" sets it
    if (value >= 60 && value <= 255) kickPwm = (int)value;
    if (!fallen) { Out.println(F("#up: already balancing")); return; }
    kickAttempts = 0;
    startKick();
    return;
  }
  if (!strcmp(name, "UT")) {                 // kick time in ms
    if (value < 100 || value > 1500) { Out.println(F("#error: UT must be 100..1500 ms")); return; }
    kickMs = (uint32_t)value;
    Out.printf("#up: kick time %lu ms\n", (unsigned long)kickMs);
    return;
  }
  if (!strcmp(name, "AU")) {                 // auto stand-up on/off
    autoUp = (value != 0);
    kickAttempts = 0;
    lyingSinceMs = millis();
    Out.printf("#up: auto stand-up %s\n", autoUp ? "ON" : "OFF");
    return;
  }
  if (!strcmp(name, "AS")) {                 // automatic setpoint on/off
    autoSetpoint = (value != 0);
    Out.printf("#sp: automatic setpoint %s (now %.2f deg)\n", autoSetpoint ? "ON" : "OFF", SETPOINT);
    return;
  }
  if (!strcmp(name, "OZ")) {                 // zero the map position: "OZ 0"
    long l, r; readEncoders(l, r);
    odoPrevL = l; odoPrevR = r;
    odoX = odoY = odoTh = odoThEnc = 0.0f;
    yawZeroDeg = gyroYawDeg;
    Out.println(F("#odo zeroed"));
    return;
  }
  if (!strcmp(name, "OG")) {                 // heading source: "OG 1" gyro (default), "OG 0" wheels
    useGyroHeading = (value != 0);
    yawZeroDeg = gyroYawDeg - odoTh * RAD_TO_DEG;   // continue smoothly from the current heading
    odoThEnc = odoTh;
    Out.printf("#odo heading from %s\n", useGyroHeading ? "GYRO" : "WHEELS");
    return;
  }
  if (!strcmp(name, "YK")) {                 // gyro yaw scale, e.g. "YK 0.98"
    if (value < 0.8f || value > 1.2f) { Out.println(F("#error: YK must be 0.8..1.2")); return; }
    gyroYawScale = value;
    prefs.putFloat("yk", gyroYawScale);       // remember it
    Out.printf("#gyro yaw scale %.4f (saved)\n", gyroYawScale);
    return;
  }
  if (!strcmp(name, "TK")) {                 // turn scale for TR, e.g. "TK 0.95"
    if (value < 0.7f || value > 1.3f) { Out.println(F("#error: TK must be 0.7..1.3")); return; }
    TK = value;
    prefs.putFloat("tk", TK);
    Out.printf("#turn scale %.4f (saved)\n", TK);
    return;
  }
  if (!strcmp(name, "LV")) {                 // "LV 1": measure the sideways IMU tilt, "LV 0": clear it
    if (value == 0) {
      gyro.resetMount();
      saveImuCal();
      Out.println(F("#imu: mount correction cleared (saved)"));
      return;
    }
    if (motorsEnabled) { Out.println(F("#error: LV needs the motors off first (M 0)")); return; }
    Out.println(F("#imu: levelling - hold the robot upright and still..."));
    const bool ok = gyro.calibrateLevel(false, true);   // sideways tilt only; keep the balance pitch
    lastUs = micros();                                   // skip the blocked time in the next dt
    if (ok) {
      saveImuCal();
      Out.printf("#imu: level OK - mount roll %.2f deg (saved)\n", gyro.getMountRoll());
    } else {
      Out.println(F("#imu: level FAILED - it moved; hold it still and try again"));
    }
    return;
  }
  if (!strcmp(name, "AV")) {                 // Allan-variance raw gyro stream: "AV 1" start, "AV 0" stop
    if (value != 0) {
      if (allanOn) { Out.println(F("#av: already streaming")); return; }
      if (motorsEnabled) { Out.println(F("#error: AV needs the motors off first (M 0)")); return; }
      allanBtWas = biasTracking;
      gyro.enableBiasTracking(false);        // measure the sensor, not the tracker
      avSeq = 0; avN = 0; allanOn = true; avSerial = (value == 2);
      Out.printf("#av: streaming raw gyro over %s, %u Hz, temp %.2f C\n", avSerial ? "USB" : "Wi-Fi",
                 gyro.getSampleRate(), gyro.getTemperature());
    } else {
      allanOn = false;
      gyro.enableBiasTracking(allanBtWas);
      Out.printf("#av: stopped after %lu packets\n", (unsigned long)avSeq);
    }
    return;
  }
  if (!strcmp(name, "BT")) {                 // gyro bias tracking (BOTGyro 2.2): "BT 1" on, "BT 0" off
    biasTracking = (value != 0);
    gyro.enableBiasTracking(biasTracking);
    prefs.putBool("bt", biasTracking);
    Out.printf("#imu: bias tracking %s (saved)\n", biasTracking ? "ON" : "OFF");
    return;
  }
  if (!strcmp(name, "YX")) {                 // yaw->pitch cross-coupling, e.g. "YX 0.03"
    if (value < -0.2f || value > 0.2f) { Out.println(F("#error: YX must be -0.2..0.2")); return; }
    YX = value;
    prefs.putFloat("yx", YX);
    Out.printf("#yaw->pitch correction %.4f (saved)\n", YX);
    return;
  }
  if (!strcmp(name, "TB")) {                 // turn balance between motors, e.g. "TB 0.2"
    if (value < -0.6f || value > 0.6f) { Out.println(F("#error: TB must be -0.6..0.6")); return; }
    TB = value;
    prefs.putFloat("tb", TB);
    Out.printf("#turn balance %.3f (saved)\n", TB);
    return;
  }
  if (!strcmp(name, "YS")) {                 // gyro yaw sign: "YS 1" or "YS -1"
    gyroYawSign = (value < 0) ? -1.0f : 1.0f;
    Out.printf("#gyro yaw sign %+.0f\n", gyroYawSign);
    return;
  }
  if (!strcmp(name, "VS")) {                 // drive speed, cm/s
    if (value < 3 || value > 60) { Out.println(F("#error: VS must be 3..60 cm/s")); return; }
    DRIVE_SPEED = value;
    Out.printf("#speed drive %.0f cm/s\n", DRIVE_SPEED);
    return;
  }
  if (!strcmp(name, "VT")) {                 // turn speed, deg/s
    if (value < 3 || value > 120) { Out.println(F("#error: VT must be 3..120 deg/s")); return; }
    TURN_SPEED = value * DEG_TO_RAD * TRACK_CM / CM_PER_COUNT;   // deg/s -> counts/s of wheel difference
    Out.printf("#speed turn %.0f deg/s\n", value);
    return;
  }
  if (!strcmp(name, "TR")) {                 // turn on the spot, degrees (+ right)
    if (fabs(value) > 720) { Out.println(F("#error: TR must be -720..720 deg")); return; }
    long l, r; readEncoders(l, r);
    headingTarget = (float)(l - r);          // start from the current heading
    turnRemainingCounts = value * TK * DEG_TO_RAD * TRACK_CM / CM_PER_COUNT;
    Out.printf("#turn %.0f deg\n", value);
    return;
  }
  if (!strcmp(name, "MV")) {                 // drive a distance in cm (+ forward)
    if (fabs(value) > 100) { Out.println(F("#error: MV must be -100..100 cm")); return; }
    posTargetCm = positionCm;                // start from where it is now
    moveRemainingCm = value;
    Out.printf("#move %.1f cm\n", value);
    return;
  }
  if (!strcmp(name, "M")) {                  // motors on/off: "M 0" / "M 1"
    motorsEnabled = (value != 0);
    if (motorsEnabled) { integral = 0.0f; resetEncoders(); }
    else { fallen = true; kickActive = false; lyingSinceMs = millis(); }   // off = treat as fallen
    Out.printf("#motors %s\n", motorsEnabled ? "ON" : "OFF");
    return;
  }
  if (!strcmp(name, "UC")) {                 // catch angle for the stand-up kick
    if (value < 4 || value > 25) { Out.println(F("#error: UC must be 4..25 deg")); return; }
    CATCH_ANGLE = value;
    Out.printf("#up: catch angle %.1f deg\n", CATCH_ANGLE);
    return;
  }
  if (!strcmp(name, "DB")) {                 // motor deadband (whole PWM steps)
    if (value < 0 || value > 60) { Out.println(F("#error: DB must be 0..60")); return; }
    MOTOR_DEADBAND = (int)value;
    Out.printf("#deadband %d\n", MOTOR_DEADBAND);
    return;
  }
  float* target = nullptr; float lo = 0, hi = 0;
  if      (!strcmp(name, "FF")) { target = &FF; lo = 0; hi = 6;   }
  else if (!strcmp(name, "TF")) { target = &TF; lo = 0; hi = 0.3; }
  else if (!strcmp(name, "KP")) { target = &KP; lo = 0; hi = 80;  }
  else if (!strcmp(name, "KI")) { target = &KI; lo = 0; hi = 400; }
  else if (!strcmp(name, "KD")) { target = &KD; lo = 0; hi = 5;   }
  else if (!strcmp(name, "KS")) { target = &KS; lo = 0; hi = 0.5; }
  else if (!strcmp(name, "KX")) { target = &KX; lo = 0; hi = 0.5; }
  else if (!strcmp(name, "KT")) { target = &KT; lo = 0; hi = 10;  }
  else if (!strcmp(name, "SP")) { target = &SETPOINT; lo = -SP_LIMIT; hi = SP_LIMIT; }
  if (!target) { Out.printf("#error: unknown gain '%s'\n", name); return; }
  if (value < lo || value > hi) { Out.printf("#error: %s must be %.2f..%.2f\n", name, lo, hi); return; }
  *target = value;
  printGains();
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

  // ---- Odometry: where on the floor is the robot? (map x/y in cm) ----
  // Start = (0,0) facing +y ("up" on the map). Heading odoTh is clockwise, rad.
  // Kept separately from the encoder resets used by the balance loops.
  {
    const float dl = (l - odoPrevL) * CM_PER_COUNT;
    const float dr = (r - odoPrevR) * CM_PER_COUNT;
    odoPrevL = l; odoPrevR = r;
    const float dc  = 0.5f * (dl + dr);
    odoThEnc += (dl - dr) / TRACK_CM;            // wheel-based heading (kept for comparison)
    if (dt > 0) encYawRate = 0.7f * encYawRate + 0.3f * ((dl - dr) / TRACK_CM * RAD_TO_DEG / dt);
    // Heading: each sensor where it is good.
    //  - while TURNING: the gyro (wheels scrub and under-report turns by ~10%)
    //  - otherwise:     the wheels (no scrub going straight, and no gyro drift)
    const float dEnc  = (dl - dr) / TRACK_CM;
    const float dGyro = (gyroYawDeg - prevGyroYawDeg) * DEG_TO_RAD;
    prevGyroYawDeg = gyroYawDeg;
    const bool turning = turnCmd != 0 || turnRemainingCounts != 0 || fabs(encYawRate) > 3.0f || kickActive;
    const float dth = (useGyroHeading && turning) ? dGyro : dEnc;
    const float mid = odoTh + 0.5f * dth;        // use the mid-step heading
    odoX  += dc * sinf(mid);
    odoY  += dc * cosf(mid);
    odoTh += dth;
  }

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

  // "MV <cm>": drive a set distance, then stop and hold there.
  if (moveRemainingCm != 0.0f) {
    driveCmd = (moveRemainingCm > 0) ? DRIVE_SPEED : -DRIVE_SPEED;
    float step = driveCmd * dt;
    if (fabs(step) >= fabs(moveRemainingCm)) { step = moveRemainingCm; }
    moveRemainingCm -= step;
    posTargetCm += step;
    if (moveRemainingCm == 0.0f) {
      driveCmd = 0;
      Out.println(F("#move done"));
    }
  } else {
    // Driving moves the position target along at the requested speed.
    posTargetCm += driveCmd * dt;
  }
  // "TR <deg>": turn on the spot by a set angle, then hold that heading.
  if (turnRemainingCounts != 0.0f) {
    turnCmd = (turnRemainingCounts > 0) ? TURN_SPEED : -TURN_SPEED;
    float hstep = turnCmd * dt;
    if (fabs(hstep) >= fabs(turnRemainingCounts)) { hstep = turnRemainingCounts; }
    turnRemainingCounts -= hstep;
    headingTarget += hstep;
    if (turnRemainingCounts == 0.0f) {
      turnCmd = 0;
      Out.println(F("#turn done"));
    }
  } else {
    headingTarget += turnCmd * dt;
  }

  const float speedError = speedCms - driveCmd;
  const float posError   = constrain(positionCm - posTargetCm,
                                     -MAX_POS_ERROR, MAX_POS_ERROR);

  // Rolling/ahead forward -> lean back (target goes the opposite way).
  const float lean = constrain(KS * speedError + KX * posError, -MAX_LEAN, MAX_LEAN);
  targetAngle = SETPOINT - lean;

  // Automatic setpoint: standing still, any steady lean means SETPOINT is off -
  // move it slowly toward the angle the robot actually needs.
  if (autoSetpoint && driveCmd == 0 && turnCmd == 0 && moveRemainingCm == 0 &&
      turnRemainingCounts == 0 && fabs(speedCms) < 8.0f && !kickActive) {
    SETPOINT += (targetAngle - SETPOINT) * dt / AUTO_SP_TAU;
    SETPOINT  = constrain(SETPOINT, -SP_LIMIT, SP_LIMIT);
  }

  // Heading: keep (left - right) at the wanted difference.
  const float headingError = (float)(l - r) - headingTarget;
  // Turning feed-forward: while turning, push BOTH wheels in opposite directions from
  // the start. Without it the easy-turning right wheel did all the work and the stiff
  // left wheel never moved (the robot pivoted around it). Live: "TF 0.08".
  turnOutput = constrain((int)(KT * headingError - TF * turnCmd), -MAX_TURN_PWM, MAX_TURN_PWM);
}

// ---------------------------------------------------------------------------
//  Serial driving: w/s forward/back, a/d turn, x or space stop.
// ---------------------------------------------------------------------------
void handleSerial() {
  static char line[24];
  static uint8_t len = 0;
  for (;;) {
    int ci = -1;
    if (Serial.available())   ci = Serial.read();        // USB
    else if (udpPos < udpLen) ci = udpIn[udpPos++];      // Wi-Fi (UDP)
    if (ci < 0) break;
    const char c = (char)ci;
    // Tuning lines start with a capital letter or '?', and end with Enter.
    if (len > 0 || (c >= 'A' && c <= 'Z') || c == '?') {
      if (c == '\n' || c == '\r') {
        if (len > 0) { line[len] = 0; handleTuneLine(line); len = 0; }
      } else if (len < sizeof(line) - 1) {
        line[len++] = c;
      }
      continue;
    }
    switch (c) {
      case 'w': driveCmd =  DRIVE_SPEED; turnCmd = 0;           break;
      case 's': driveCmd = -DRIVE_SPEED; turnCmd = 0;           break;
      case 'a': driveCmd = 0;            turnCmd = -TURN_SPEED; break;
      case 'd': driveCmd = 0;            turnCmd =  TURN_SPEED; break;
      // Curves (two keys at once in the driver): drive and turn together.
      case 'q': driveCmd =  DRIVE_SPEED; turnCmd = -TURN_SPEED * CURVE_TURN; break;   // W+A
      case 'e': driveCmd =  DRIVE_SPEED; turnCmd =  TURN_SPEED * CURVE_TURN; break;   // W+D
      case 'z': driveCmd = -DRIVE_SPEED; turnCmd = -TURN_SPEED * CURVE_TURN; break;   // S+A
      case 'c': driveCmd = -DRIVE_SPEED; turnCmd =  TURN_SPEED * CURVE_TURN; break;   // S+D
      case 'x':
      case ' ':
        driveCmd = 0; turnCmd = 0;
        moveRemainingCm = 0;            // also cancels an "MV" move
        turnRemainingCounts = 0;        // ...and a "TR" turn
        // Hold position where we are now, instead of rolling back.
        posTargetCm = positionCm;
        { long l, r; readEncoders(l, r); headingTarget = (float)(l - r); }
        break;
    }
  }
}

// ---------------------------------------------------------------------------
//  Encoders (x2 decoding on C1).  If a wheel counts the wrong way, flip
//  ENC_L_SIGN / ENC_R_SIGN (or swap that motor's C1 and C2 wires).
// ---------------------------------------------------------------------------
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

void readEncoders(long &l, long &r) {
  portENTER_CRITICAL(&encMux);
  l = encL;
  r = encR;
  portEXIT_CRITICAL(&encMux);
}

void resetEncoders() {
  portENTER_CRITICAL(&encMux);
  encL = 0;
  encR = 0;
  portEXIT_CRITICAL(&encMux);
  odoPrevL = 0; odoPrevR = 0;   // odometry keeps its x/y/heading across this reset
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
//  PWM - the LEDC API changed between esp32 core 2.x and 3.x.
// ---------------------------------------------------------------------------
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

// ---------------------------------------------------------------------------
//  Motors (TB6612FNG)
// ---------------------------------------------------------------------------
// Apply a signed balance command plus a turn difference (-255..255).
void setMotors(int output, int turn) {
  // TB shifts the turn effort between the motors (they don't respond equally).
  int left  = constrain(output - (int)lroundf(turn * (1.0f + TB)), -MAX_PWM, MAX_PWM);
  int right = constrain(output + (int)lroundf(turn * (1.0f - TB)), -MAX_PWM, MAX_PWM);

  if (left  != 0 && abs(left)  < MOTOR_DEADBAND) left  = (left  > 0) ? MOTOR_DEADBAND : -MOTOR_DEADBAND;
  if (right != 0 && abs(right) < MOTOR_DEADBAND) right = (right > 0) ? MOTOR_DEADBAND : -MOTOR_DEADBAND;

  drive(PWMA, 0, AIN1, AIN2, left  * MOTOR_L_SIGN);
  drive(PWMB, 1, BIN1, BIN2, right * MOTOR_R_SIGN);
}

// Coast: both inputs LOW, PWM 0.
void stopMotors() {
  digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW);
  writePwm(PWMA, 0, 0);
  writePwm(PWMB, 1, 0);
}

// One TB6612 channel: IN1/IN2 set direction, PWM sets speed.
void drive(uint8_t pwmPin, uint8_t channel, uint8_t in1, uint8_t in2, int speed) {
  const bool forward = (speed >= 0);
  const int  duty = constrain(abs(speed), 0, MAX_PWM);
  digitalWrite(in1, forward ? HIGH : LOW);
  digitalWrite(in2, forward ? LOW  : HIGH);
  writePwm(pwmPin, channel, duty);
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
 *  1. BALANCE ONLY: set KS = KX = KT = 0. Tune KP, KD, KI until it stands,
 *     even if it drifts. Set SETPOINT to the angle where it balances by hand.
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
