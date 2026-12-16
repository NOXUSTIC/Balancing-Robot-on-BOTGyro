# Self-Balancing Robot - project notes

ESP32 Dev Module + TB6612FNG + 2 encoder gear motors + ASM330LHH IMU (BOTGyro library).
Saved 2026-11-28, before soldering everything onto a compact board.

## Folder contents

| Folder | Sketch | What it does |
|---|---|---|
| 1_Tests | MotorEncoderTest | Runs each motor both ways, checks both encoders, prints a PASS/CHECK summary |
| 1_Tests | EncoderPinDiag | Shows raw HIGH/LOW changes on every encoder pin (finds dead or shorted wires) |
| 1_Tests | DirectionCheck | Both wheels forward 3 s, then backward 3 s - checks the wheels turn together |
| 1_Tests | TiltTest | Prints the tilt angle with the **motors off** - used to check the IMU and find SETPOINT |
| 1_Tests | CountsPerRev | Motors off, prints encoder counts - turn one wheel once by hand to get COUNTS_PER_REV |
| 1_Tests | WheelReaction | Tip forward -> wheels forward, tip back -> wheels back (low power, cuts out past 45 deg) |
| 2_Balancing | SelfBalancingESP32 | Balancing with encoders (speed, position and heading loops) |
| 2_Balancing | SelfBalancingLearning | Same, plus self-tuning (model learning + simulator + safe real-robot trials) |

All sketches need the **BOTGyro** library (in `Documents/Arduino/libraries/BOTGyro`).
Board: **ESP32 Dev Module**, Serial Monitor at **115200** baud.

## Wiring (final, tested)

**IMU (ASM330LHH)**

| IMU | ESP32 |
|---|---|
| SDA | GPIO 21 |
| SCL | GPIO 22 |
| VDD | 3V3 |
| GND | GND |

**TB6612FNG**

| TB6612 | Connect to |
|---|---|
| PWMA / AIN1 / AIN2 | GPIO 25 / 26 / 27 (left motor) |
| PWMB / BIN1 / BIN2 | GPIO 32 / 33 / 13 (right motor) |
| STBY | 3V3 (always on) |
| VCC | 3V3 |
| VM | Motor battery + (max 13.5 V) |
| GND | Battery -, ESP32 GND (all grounds joined) |
| AO1 / AO2 | Left motor M1 / M2 |
| BO1 / BO2 | Right motor M1 / M2 |

**Encoders** (motor pins: M1 GND C1 C2 VCC M2)

| Motor | C1 | C2 | VCC | GND |
|---|---|---|---|---|
| Left | GPIO 18 | GPIO 19 | **3V3** | GND |
| Right | **GPIO 23** | GPIO 17 | **3V3** | GND |

> GPIO 16 is no longer used. Right C1 was moved from 16 to 23 while chasing a
> fault (C1 stuck LOW - turned out to be a wiring short, fixed by rewiring).

## Settings already in the balancing sketches

| Setting | Value | How it was found |
|---|---|---|
| MOTOR_L_SIGN | +1 | DirectionCheck |
| MOTOR_R_SIGN | -1 | DirectionCheck (right motor is mirrored) |
| ENC_L_SIGN | +1 | re-measured after soldering (C1/C2 ended up swapped; was -1 before) |
| ENC_R_SIGN | +1 | re-measured after soldering (C1/C2 ended up swapped; was -1 before) |
| Upright angle | -1.7 deg | TiltTest at rest, before and after soldering (used by WheelReaction) |
| Tilt axis | accel Y/Z, gyro X | TiltTest - correct, no change needed |
| Angle sign | forward tilt = positive | TiltTest - correct, no change needed |

## Test results (before soldering)

- Both motors: ~3,800-4,000 encoder counts/s at PWM 150. Both channels OK.
- Left wheel turned ~9-13% less than the right in later runs - check it isn't rubbing.
- IMU found at 0x6A, gyro noise ~0.1 deg/s at rest, calibration OK.
- Resting angle -1.8 to -3.2 deg (IMU not perfectly level - SETPOINT handles this).
- WheelReaction: correct reaction both ways, 45 deg cut-out works.

## After soldering (2026-11-29)

All tests re-run and passing: MotorEncoderTest, DirectionCheck, TiltTest, WheelReaction.
Only change needed: both encoder signs flipped to +1 (C1/C2 swapped during soldering).
IMU axis and angle sign unchanged. The ESP32 now shows up on COM6 (different USB socket).
USB dropped out a few times while handling - check the cable / USB connector solder joints.

## Still to do

1. ~~Re-run the tests after soldering~~ - done.
2. ~~Check IMU axis/sign~~ - done, unchanged.
3. ~~Find SETPOINT~~ - done 2026-11-29: hand-held balance point read +0.2 to +2.1 deg
   (slow drift while holding), so `SETPOINT = 1.0` in both balancing sketches.
   Fine-tune on the floor: robot creeps backward -> raise SETPOINT, forward -> lower it.
4. ~~Measure COUNTS_PER_REV~~ - done: 716 counts per wheel turn (CountsPerRev test). One turn = 14.5 cm.
5. ~~Set `WHEEL_DIAMETER_CM`~~ - done: 4.6 (46 mm wheels).
6. First balance with **SelfBalancingESP32**, starting with `KS = KX = KT = 0`
   (tuning order is at the bottom of that sketch).
7. Once it stands, copy the gains into `DEFAULT_GAINS` in **SelfBalancingLearning**.

## Soldering tips

- Join **all grounds** at one point: battery -, TB6612 GND, ESP32 GND, IMU GND, both encoder GNDs.
- Encoder VCC and IMU VDD on **3V3 only** - never 5 V or the battery.
- Keep motor wires (M1/M2, VM) away from the encoder and I2C wires, or twist each pair.
- Mount the IMU **firmly**, ideally near the wheel axle, flat like it is now (Z axis up).
- Power the ESP32 through USB or VIN (via a 5 V regulator) - never the battery straight onto 3V3.
- Check for shorts between 3V3 and GND with a multimeter **before** first power-up.
  (A short here earlier made the ESP32 stop responding.)

## First balance (2026-11-29)

**It balances on its own.** SelfBalancingESP32 with KP=22, KI=120, KD=0.9, SETPOINT=1.0, and
KS=KX=KT=0 (outer loops off, set in the 2_Balancing copy only).
40 s without falling. Angle -2.5 to +4.2 deg (mean ~+1), constant small wobble (~±2.5 deg).
Drifted ~11 cm then back to ~4.5 cm. Turned slowly on the spot (KT off).
Next: KT (heading), then KS (speed), then KX (position), then SelfBalancingLearning.

### Tuning log (SelfBalancingESP32, 2026-11-29)

| Run | KP | KD | KS | SETPOINT | Result |
|---|---|---|---|---|---|
| 1 | 22 | 0.9 | 0 | 1.0 | Stands. Fast buzzy shake. Drifted 11 cm, turned slowly |
| 2 | 17 | 0.9 | 0 | 1.0 | Buzz WORSE. Ran away backward ~13 m |
| 3 | 22 | 0.6 | 0.03 | 1.5 | Buzz less, no runaway, stayed within 21 cm. Wobble std-dev 1.55 deg |
| 4 | 22 | 0.45 | 0.03 | 1.5 | Best so far: wobble std-dev 0.72 deg, angle -0.6..+3.5, stays within +-5.5 cm, barely turns |

| 5 | 22 | 0.45 + 25 Hz rate filter | 0.03 | 1.5 | Buzz about the same, wobble worse (std-dev 1.34). Filter turned off again |
| 6 | 22 | 0.45 | 0.03 + KT 1.5 | 1.5 | BEST: nearly motionless (speed rms 0.8 cm/s), heading held to 0.1 cm, wobble std-dev 0.78 deg |

Buzz comes from the D term reacting to motor vibration - lowering KD helps, KP does not.
The 25 Hz filter did not help, so the remaining buzz is probably gearbox play (backlash) - a mechanical fix.

## Live tuning + auto-tune (added 2026-11-29)

2_Balancing/SelfBalancingESP32 now accepts gain changes over Serial while it balances
(no upload, no restart): send KP 22, KD 0.45, KX 0.05, SP 1.5 ... or ? to print them.
Telemetry also shows out (average motor power), uzz (how much the motor command jumps
between samples - the buzz meter) and allen.

Tools/AutoTune.ps1 tries a list of values for one gain on the live robot, measures each
(wobble, buzz, drift, speed), keeps the best and sets it:

    powershell -ExecutionPolicy Bypass -File Tools\AutoTune.ps1 -Gain KX -Values 0.02,0.04,0.06

Live changes are lost on reset - copy the winners into the sketch afterwards.

## Driving problem - findings (2026-11-29)

Balancing works (best: KP 22, KI 120, KD 0.45, KS 0.03, KT 1.5, SP 1.5 - run 6).
**Driving forward does not work**: with MV 15 / MV 30 the robot visibly leans forward
(up to 6-7 deg, confirmed by eye) but the wheels never roll, even with a strong position
loop (KX 0.15) or drive feed-forward (FF 3-4).

What we found:
- Not the IMU: the lean is real (seen from the side).
- Not a third contact point: only the two wheels touch the floor; it falls when unpowered.
- Not the surface: hard floor.
- Gearbox friction/play is larger than gravity's pull at small leans (deadband test: wheels
  start at PWM 13-15, left-forward 24). Robot can hold a 5 deg lean with ~0 motor push.
- The constant buzz (buzz meter ~9-14) has the same cause: the body rocks inside the gear play.
- **Power wiring fault:** the robot kept balancing with the motor battery OFF, so the TB6612
  VM pin is being fed from the ESP32 side. Check VM to GND with battery off + USB on (must be 0 V).

Fixes to try, in order:
1. Mount the battery / heaviest part higher (10-15 cm above the axle) -> more pull per degree.
2. Fix the VM wiring so the motors get the full battery voltage (and only from the battery).
3. Free up the left wheel (rubbing / tight gearbox in the forward direction).
4. If still needed: lower-friction gear motors.
Check: with all power off, tilt it ~5 deg forward and let go - it should fall by itself.
After any change: re-run DeadbandTest, re-measure SETPOINT (TiltTest), then re-tune.

## Battery moved to the top (2026-11-30)

New balance point measured with TiltTest (motors off): about -2.0 deg (held -2.8 to -1.6).
SETPOINT = -2.0 in all balancing sketches (was 1.5). Gains need re-checking - start from run 6.
Results with the battery on top (run 6 gains, SP -2.0):
- Balance at rest: wobble 0.42 deg, buzz 6.4 - best so far (run 6 was 0.78 / ~10-14).
- Lean test: motors now need +1.5..+8.8 push to hold a lean (was ~0) - gravity pulls a bit now,
  but it can still hold a 6 deg lean while rolling only 2 cm.
- MV 15: 0.0 cm. Holds a 0.6 deg lean with push +9..+13, just under the 13-24 the wheels need to start.
- DB 18 (deadband): buzz doubled (13.3), wobble 0.61, MV 15 still 0.3 cm -> keep DB 0.
Next: fix the VM wiring / give the motors full battery voltage, free the left wheel.

## Wireless: Wi-Fi + OTA (added 2026-11-30)

2_Balancing/SelfBalancingESP32 joins your Wi-Fi (details in secrets.h in the same folder -
**keep that file private**, don't share or upload it). Without it the robot still works over USB.
- **OTA uploads:** Tools\OtaUpload.ps1 -Address <robot IP> (motors switch off when it starts - hold the robot).
- **Telemetry + commands over Wi-Fi (UDP 4210):** everything that works over USB works over Wi-Fi.
  Tools\RobotLink.ps1 gives one interface for both; AutoTune.ps1 -Address <robot IP> uses it.
- **M 0 / M 1:** motors off / on, keeping the angle telemetry - for finding SETPOINT by hand, no TiltTest needed.
- The robot prints its IP on USB when it connects: #wifi: connected, IP .... Name: alancebot.local.
- Without USB, the ESP32 needs power from the battery via the 5 V regulator to VIN.

SETPOINT refined (2026-11-30, all over Wi-Fi): -2.3 from a 20 s average was still too far forward - the robot crept ~1.9 m forward. At -3.6 the creep stopped (0.9 cm net in 20 s, average angle -3.53), so SETPOINT = -3.5 in all sketches. Hand measurement (-2.0) was 1.5 deg off - let the robot find it itself.

### DRIVING WORKS (2026-11-30)
With the battery on top and SETPOINT -3.5, over Wi-Fi: MV 15 moved **16.7 cm** and kept its balance.
Top speed 16.4 cm/s, overshot to ~21 cm, settled at ~16-18 cm. Live gains: KP 22, KI 120, KD 0.45,
KS 0.08, KX 0.04, KT 1.5, FF 1.5, DB 0 (KS/KX not yet saved in the sketch - it still has KS 0.03, KX 0).
Root cause of the earlier failures: weight too low + SETPOINT 1.5-5 deg off.

### Overshoot tuning (2026-11-30, over Wi-Fi)
MV 15 forward + back for each setting (overshoot / stop error):
KS 0.08 KX 0.04: 3.0 / 1.8 cm | KS 0.12 KX 0.04: 2.0 / 3.5 | KS 0.16 KX 0.04: 1.0 / 1.6 |
KS 0.12 KX 0.06: 1.5 / 1.5 | KS 0.16 KX 0.06: 2.5 / 1.1 | **KS 0.20 KX 0.06: 0.5 / 0.7 (best, set live)**.
Best was the edge of the sweep - try KS 0.24-0.28 / KX 0.06-0.08 next. Not yet saved in the sketch.
Follow-up sweep: KS 0.20/0.06 8.14 (repeat - results vary run to run) | 0.24/0.06 1.80 | **0.28/0.06 2.01, lowest buzz 3.0** | 0.24/0.08 3.90 | 0.28/0.08 2.37.
Chosen: **KS 0.28, KX 0.06** (robust across both KX values, buzz down to ~3). Saved in 2_Balancing/SelfBalancingESP32,
and as DEFAULT_GAINS in 2_Balancing/SelfBalancingLearning (22, 120, 0.45, 0.28, 0.06).

### Saved over Wi-Fi (OTA, 2026-11-30 14:03)
Firmware with the tuned settings is on the robot (confirmed: ? reports #build Nov 30 2026 14:03:10).
New: **startup safety** - after any restart / OTA upload the motors stay OFF until the robot is stood
upright (within 5 deg of SETPOINT). ? now also prints the build time and uptime.
OTA note: hold the robot or lay it flat during uploads; the motors switch off when the upload starts.

### Self-righting + exact turns (2026-11-30, build 14:18:53, over Wi-Fi)
New commands: UP <pwm> = one stand-up kick (toward the lean, up to UT ms, default 255 / 400 ms),
AU 1 / AU 0 = automatic stand-up when lying still (max 3 tries), TR <deg> = turn on the spot
(+ right; uses TRACK_CM = 16.4), telemetry hdg = heading in degrees. Stuck guard: leaning >20 deg
for 1 s while balancing -> motors off. Note: bare commands need a number (UP 255, not UP).
Results: from resting at -26.8 deg, UP 255 kicked backward and was caught at -9.9 deg, swung +-28 deg
for ~1 s, then balanced. TR 90 -> 89.8 deg, TR -90 -> -89.7 deg, no falls.
To improve: the swing right after the catch (close to the 45 deg limit) - try a softer/shorter kick.

### Kick tests stopped by a RESET (2026-11-30)
First test kick (255 / 400 ms / catch 10) stood it up (peak swing 27.9 deg), then the ESP32 restarted
(uptime 10 s) during the hard swing - almost certainly a BROWNOUT from motor current. Together with the
USB dropouts and "motors run with the battery off", this points to the power wiring:
battery+ -> VM directly AND separately -> 5 V regulator -> ESP32 VIN; VM must NOT touch the ESP32's
3V3/5V/VIN; regulator >= 1 A; 470-1000 uF capacitor across VM/GND at the TB6612; one common GND.
Firmware (next upload) prints the last reset reason with ? - look for BROWNOUT.

## Keyboard driving (WASD over Wi-Fi)
Double-click Tools\Drive.bat (or run Tools\Drive.ps1 -Address <robot IP>).
Hold W/S = forward/back, hold A/D = turn, hold W+A / W+D / S+A / S+D = curves (turn at 60%),
release = stop and hold position, Space = stop, 1-5 = speed level (10/15/20/25/30 cm/s, turn 15/21/30/40/50 deg/s),
M = motors off/on (emergency stop), U = stand up, Q/Esc = quit. Keys only work while that window is in front.
Avoid U (kick-up) until the power wiring is fixed - hard kicks can brown out the ESP32.
Live speed commands: `VS <cm/s>` drive speed (3-60), `VT <deg/s>` turn speed (3-120). Reset to 15 cm/s / 21 deg/s on restart.

## Map, route recording and replay (2026-12-03)
Firmware: odometry from the wheel encoders - telemetry ox, oy (cm) and oth (deg, clockwise from +y).
OZ 0 zeroes it (this spot = (0,0), facing up). Track width 16.4 cm.
**Desktop: "Robot Map Controller"** (Tools\RouteController.bat) - a window with a live 2D map:
- drive with the keyboard as before (WASD, curves, 1-5 speed, Space, M);
- **Record (R)**: zeroes the position, logs the path while you drive; Stop -> simplified into waypoints (corners, 4 cm tolerance);
- **Save / Load**: routes are JSON files in Routes\;
- **Replay (P)**: put the robot back at the START facing the same way; it turns toward each waypoint (TR)
  and drives to it (MV), re-checking its position at every waypoint. Space / Esc / any WASD key stops it.
Limits: position drifts slowly (wheel slip), replay is turn-then-drive (stop-and-go), routes live on the PC.
Replay fixes (2026-12-03): segments you drove in REVERSE are replayed in reverse (recorded with the
robot's heading -> everse list in the route file; older routes: a target more than 110 deg off is
treated as reverse). Long segments (>100 cm) and misses are finished with up to 3 re-aim corrections
(6 cm tolerance) instead of skipping to the next waypoint.

## Self-adjusting setpoint + gyro heading (2026-12-03, build 17:18)
- **Automatic setpoint**: while standing still, a steady lean from the position loops slowly corrects SETPOINT
  (time constant 15 s, limit +-15 deg); saved to flash at most once a minute and loaded at start-up.
  AS 0 / AS 1 switch it off/on; telemetry field sp shows it. Found +2.3 deg after the battery was moved.
- **Start anywhere near upright**: held still within 15 deg of upright for 1.5 s -> starts there and fine-tunes.
- **Wheel spacing** 160 mm (TRACK_CM 16.0).
- **Map heading**: gyro while turning (the wheels under-report turns by ~10% because of scrub), wheels
  otherwise (no drift). Tests: TR 90 -> map 98-100 deg (wheels 89-90); 8 s still -> 0.00 deg; 30 cm straight -> 0.1 deg.
  Telemetry eth = wheel-only heading for comparison; OG 0 uses wheels only. Last reset reasons showed one BROWNOUT.
Replay fixes (2026-12-03 evening, from the replay logs):
- Stale position after a reset: recording/replay now wait for the robot's "#odo zeroed" and ignore older
  position updates (one could arrive late and make the first move a wrong 141 deg turn / add a bogus point).
- After "move done" it waits until the robot has really stopped (|speed| < 3 cm/s for 0.5 s) before turning
  (it turned while still rolling and fell). Long straights are driven in 60 cm pieces.
- Turns are commanded at 90% (the robot really turns ~10% more than its wheels report); the gyro-based heading
  check corrects what's left.
- Falls just before the robot switched off were probably the low battery.
Wheel diameter corrected to **47 mm** (2026-12-04) - was 46 mm, distances were 2% short. Re-record routes after this change.
Gyro calibration (2026-12-04): a full turn the gyro measured as 360 deg was really ~352 deg (stopped 5-10 deg
short of the tape mark), so the gyro reads ~2% high -> gyro yaw scale 0.98 (live YK <value>, saved in flash).
The robot also drifts ~5 cm to the right per full turn on the spot (stiffer left wheel). Controller turn
commands now 95% (TurnScale). Closed 4 m loop before this: ended 16.65 cm left / 15 cm ahead of the start.
Final heading (2026-12-04): after the gyro calibration the replay ended ON the end mark but facing 30 deg left. Recordings now save the end heading (endHeading in the route file) and the replay turns to it after the last waypoint (within 3 deg, up to 3 tries). Older routes have no end heading - the final turn is skipped.
Turning fix (2026-12-04, build 10:31): turns used only the right wheel (left wheel moved -0.6 / -0.3 cm on 45 deg turns - the robot pivoted around the stiff left wheel, causing the ~55 mm shift per full turn). Added a turning feed-forward TF = 0.08 PWM per count/s (live TF): now TR 45 -> left 6.6 / right -5.8 cm, TR -45 -> left -5.2 / right 7.5 cm (both wheels share the turn). Forward/back drive was already equal (14.0 / 13.9 cm).

## 2026-12-04 Shake test (20-30 s telemetry per setting, standing still, Wi-Fi)
| KD / KP | tilt sd (deg) | buzz avg / peak | avg |PWM| |
|---|---|---|---|
| 0.45 / 22 (old) | 0.33-0.34 | 1.18-1.33 / 6.0-6.3 | 7 |
| **0.35 / 22 (new)** | 0.33-0.36 | 0.87-1.10 / 3.6-4.1 | 6.5-7 |
| 0.25 / 22 | 0.38 | 0.96 / 3.4 | 7 (sway faster, 1.8 Hz) |
| 0.55 / 22 | 0.46 | 8.73 / 19.6 | 22 (much worse) |
| 0.35 / 19 or 25 | 0.32-0.41 | ~1.0 | ~6.5 (no clear gain) |
Result: shaking is driven by the KD term; KD default changed to 0.35 in source (needs OTA to become permanent).
Remaining jitter is ~1 PWM around a 7 PWM average: inside the gearbox play -> mechanical (backlash, IMU mount, stiff left wheel).

## 2026-12-04 Turn drift fix (after left wheel was freed)
Symptom: TR 90 pivoted around the left wheel (L 5-7 cm, R 18-20 cm), centre moved ~6-7 cm per 90 deg turn and stayed there.
- TF 0 / 0.08 / 0.15: no change. New TB (turn balance between motors, saved in flash) 0 / 0.2 / 0.4: almost no change -> not the motors. TB left at 0.
- Cause: IMU not level sideways -> turn rate leaks into the pitch gyro -> robot "catches" a fake tilt and rolls.
- New YX = yaw->pitch correction (pitchRate -= YX * yawRate), live command, saved in flash.
| YX | left share | centre drift per 90 deg |
|---|---|---|
| +0.03 | 9% | 10.4 cm |
| 0 | 23-30% | 5-7 cm |
| -0.03 | 44% | 1.4 cm |
| **-0.035** | **52%** | **-0.6 cm** |
| -0.04 | 54% | -1.0 cm |
| -0.05 | 59% | -2.3 cm |
Standing still at YX -0.035: tilt sd 0.36 deg, buzz 1.08 avg / 3.7 peak (unchanged). Build 13:38:30.
If the IMU board is ever re-mounted/levelled, re-tune YX (likely back near 0).

## 2026-12-04 Turn calibration (TK)
New TK = turn scale for "TR <deg>" (saved in flash). TK 1.0: 90 deg commands turned ~95.8 deg (gyro). TK 0.95: 90 -> 90.0 avg,
360 -> 362.5 / -358.3, 180 -> 182.3 / -176.8 (within ~1%), centre stays within ~1 cm. Build 13:49:11.
Map controller TurnScale changed 0.95 -> 1.0 (the robot now does the scaling itself).

## 2026-12-09 BOTGyro 2.2.0 on the robot (build Dec 9 21:54:49)
Firmware rebuilt with BOTGyro 2.2.0 (new shared core, single burst read); new features not enabled yet.
New status line: "#imu BOTGyro 2.2.0 temp 24.5 C rate 223 Hz bias 1.253 -1.622 -0.282 dps".
Same tests as before, results unchanged within run-to-run spread:
| | before (2.1, Dec 4) | BOTGyro 2.2 |
|---|---|---|
| tilt sd | 0.33-0.40 deg | 0.42 deg |
| buzz avg / peak | 0.87-1.33 / 3.6-6.3 | 1.17 / 4.5 |
| position sd | 0.13-0.38 cm | 0.15 cm |
| turn: left share / drift / heading err | 52% / -0.6 cm / 0.0 deg | 47% / 0.7 cm / +0.5 deg |
Test scripts now kept in Tools: ShakeTest.ps1, TurnTest.ps1.

## 2026-12-09 BOTGyro 2.2 calibration on the robot (build Dec 9 22:20:09)
New commands: LV 1 = measure sideways IMU tilt (motors off, held upright + still; saved), LV 0 = clear;
BT 1/0 = BOTGyro bias tracking (saved). Status line "#imu mount roll .. YX .. tracking .. still .. temp coeff ..".
- LV 1 measured mount roll 1.41 deg (hand-tuned YX -0.035 corresponds to ~2.0 deg).
| Turn correction | centre drift per 90 deg |
|---|---|
| none (Dec 4) | 5-7 cm |
| YX -0.035 hand-tuned (Dec 4) | 0.6 cm |
| LV only (automatic), YX 0 | 1.8 / 0.7 cm |
| LV + YX -0.0104 (kept) | 0.2 cm |
- First turn test after M 1 was invalid: robot was still rolling back ~37 cm after a hand-start at the wrong angle; wait until it settles.
- BT 1: balancing unchanged (tilt sd 0.42, buzz 1.12 / 3.85). Never "still" while balancing, so it only learns when resting.
- Remaining gap after LV: accel X offset error / sensor twist; a 6-pose accel calibration (sensor off the robot) would tighten it.
Kept: LV 1.41 deg, YX -0.0104, BT ON.

## Allan variance test
Measures the gyro's own noise (ARW, deg/sqrt(h)) and bias instability (deg/h): the numbers for comparing
BOTGyro against the MPU6050 / BNO086. The firmware streams every raw gyro sample (224 Hz):
AV 2 over the USB cable (no losses, used by default when the robot is plugged in), AV 1 over Wi-Fi, AV 0 stops.
How to run it: double-click **Robot Allan Test** on the desktop (= Tools\AllanTest.bat).
1. Robot lying flat on a solid table, plugged into the PC by USB (a data cable, not charge-only), PC plugged in.
2. Close the Map Controller and Robot Driver.
3. Press Enter for 3 h (or type hours). The PC is kept awake; don't touch the robot, cable or table.
4. At the end it runs Tools\allan.py, prints ARW + BI per axis and opens Logs\allan-<date>.png.
If data stops, the window shows "NO DATA from the robot" in red and keeps retrying.
Ctrl+C stops early and still analyses what was recorded (less than 1 h gives no reliable BI).
Afterwards the motors are off: send M 1 or restart the robot.

### Result (2026-12-16, 3 h over USB, ASM330LHH at 224 Hz, robot lying still)
![Allan deviation](Results/allan-2026-12-16.png)

| | X | Y | Z (heading) |
|---|---|---|---|
| Angle random walk (noise) | 0.33 deg/sqrt(h) | 0.28 deg/sqrt(h) | 0.21 deg/sqrt(h) |
| Bias instability (drift floor) | 3.0 deg/h | 1.25 deg/h | 2.4 deg/h |
| Best averaging time | ~6 min | ~22 min | ~2 min |

- 3.00 h recorded, 0.001 % packets lost. The first 11 min were left out: the robot was bumped right after the start.
- Temperature 22.6 -> 23.2 C warm-up in the first ~25 min, then within +-0.2 C.
- Noise is close to the datasheet; drift 1-3 deg/h. Balancing is not affected (the accelerometer corrects pitch/roll);
  only heading drifts freely, ~2.4 deg/h, small next to wheel slip and turn errors.
- Small ~10 Hz vibration visible on X only (bump at tau 0.02-0.05 s), too small to matter.
- Earlier tries over Wi-Fi lost 35-41 % of the data and broke off when the hotspot or the PC's network changed;
  the 1.45 h Wi-Fi run gave the same noise (0.16-0.25 deg/sqrt(h)), which is why the test now records over USB.
- Next: let the robot warm up ~20 min before precise runs, learn the temperature coefficient
  (it is still 0), and blend wheel-encoder heading with the gyro heading.

## 2026-12-17 Setpoint reset + turn test re-run
- The saved SETPOINT had become -11.9 deg (an accidental hand start: holding the robot still at an angle for 1.5 s
  makes it take that angle as SETPOINT and save it). The robot leaned, ran off and browned out.
  Fixed with SP -3.5; the auto-setpoint then settled and saved **+1.9 deg** (the balance point moved after the
  battery was taken off and refitted on Dec 16). It then held its spot within ~5 cm.
- Turn test (Tools\TurnTest.ps1, four 90 deg turns per run, three runs per setting, in rotating order).
  "No correction" cancels the stored level calibration in software (YX +0.0246 = the 1.41 deg mount roll)
  instead of erasing it.

| Setting | Run 1 | Run 2 | Run 3 | Average centre drift per 90 deg | Left wheel share |
|---|---|---|---|---|---|
| No correction (YX +0.0246) | 4.3 cm | 4.0 cm | 5.0 cm | **4.4 cm** | 29-33 % |
| Level calibration only (YX 0) | 1.9 cm | 1.4 cm | 2.9 cm | **2.1 cm** | 38-44 % |
| Calibration + fine-tune (YX -0.0104, kept) | -0.1 cm | 0.1 cm | 0.6 cm | **0.2 cm** | 48-50 % |

Heading error within 0.1-1.3 deg of 90 in all runs. The calibration alone halves the drift; with the fine-tune
it is ~95 % lower and the robot turns on the spot with both wheels sharing the turn evenly.

## Wi-Fi (2026-12-16)
The robot joins the home Wi-Fi first and falls back to the phone hotspot after 20 s (WIFI_SSID2 in secrets.h).
All PC tools find it by name: balancebot.local.
