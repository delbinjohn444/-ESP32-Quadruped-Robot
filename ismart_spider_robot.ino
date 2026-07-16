/*
 * ============================================================
 *   iSMART BOT — Quadruped Walking Robot Firmware v3.9.5
 *   Hardware : ESP32 DevKit V1
 *              PCA9685  → I2C Bus 0 : SDA=D21, SCL=D22
 *              SSD1306  → I2C Bus 1 : SDA=D25, SCL=D26  ← SEPARATE BUS
 *              8x MG90S servos (2 per leg)
 *   Control  : WiFi Web UI (Access Point mode)
 *
 *   v3.9.5 CHANGES (wave pose ported from the Sesamo reference):
 *
 *   doWave() now reproduces Sesamo's runWavePose() choreography:
 *   stand → 200ms → weight-shift (R4/L2/R1) + raise the FRONT-LEFT
 *   paw → 200ms → paw up → 300ms → 4 wags at 300/300 ms → stand.
 *   Support-leg angles are translated through the same per-joint
 *   frame maps the walk engine uses; the wag itself uses a dedicated
 *   wave band (WAVE_L3_UP/WAVE_L3_DOWN) because Sesamo's L3=180 lies
 *   outside the walk affine's anchor range. Timings and repeat count
 *   match the reference exactly. Walk engine, translation layer, and
 *   all other poses untouched.
 *
 *   v3.9.4 CHANGES (R3 uniformity fix — per-servo knee calibration):
 *
 *   R3 moved non-uniformly because v3.9.2/3 mapped BOTH front knees
 *   through one shared anchor pair, assuming perfect L/R mechanical
 *   mirroring. Real horn-tooth offsets and asymmetric chassis
 *   clearance shift R3's correct band relative to L3's, so R3 planted
 *   at the wrong depth and dragged/stalled under load. v3.9.4:
 *   1. Independent PLANT/LIFT anchors per knee, in PHYSICAL servo
 *      degrees (L3_PLANT_PHY/L3_LIFT_PHY, R3_PLANT_PHY/R3_LIFT_PHY),
 *      with a documented 5°-step tuning procedure for R3.
 *   2. Hard per-servo safety windows (L3 20–88, R3 92–160) clamped on
 *      every walk write — no tuning value can drive a knee into the
 *      ~90° chassis-strike region on either side.
 *   3. R3's physical target is converted to logical (180 - phy) so
 *      the existing setServoR mirror reproduces it exactly —
 *      mirroring logic unchanged, applied once.
 *   Defaults equal the working v3.9.2 positions, so nothing moves
 *   differently until you trim R3. Applies identically to forward,
 *   backward, left, right, and the end-of-burst stand — all four
 *   movement functions and every waypoint remain untouched.
 *
 *   v3.9.3 CHANGES (code optimization — ZERO movement changes):
 *
 *   The gait, waypoints, timing, translation math (FK_PLANT/FK_LIFT
 *   affine map), and mirroring are all byte-identical to v3.9.2. The
 *   firmware just stops doing wasted work:
 *   1. setServoRaw() now skips the I2C transaction when a channel is
 *      already at the commanded angle (with a first-write guard so the
 *      boot pose always drives every servo). The walk sequences and
 *      the smooth interpolator re-command unchanged positions
 *      constantly — each used to cost a full PCA9685 write.
 *   2. "rest" pose transition is latched: it runs once on entry
 *      instead of re-interpolating every 280 ms gate tick, which
 *      blocked the loop ~90 ms per tick forever while resting.
 *   3. Dead state removed: walkPhase and faceFrame (written, never
 *      read) and the unused poseRest() snap variant.
 *   4. runStandPose(const char*) — no temporary String heap
 *      allocation at the end of every stride burst.
 *   5. Unsigned-safe millis() compare in pressingCheck(int).
 *
 *   v3.9.2 CHANGES (front-knee calibration REDONE — walking fixed):
 *
 *   The v3.9.1 front-knee fix (60 - x) was a blanket -30° offset. It
 *   stopped the chassis strike but crippled walking: plant moved to 60
 *   while the rear knees still plant at 90, so the body pitched
 *   nose-down, the front feet lost ground pressure, and stance stopped
 *   producing traction — feet dragged, stride collapsed, forward and
 *   backward became weak.
 *
 *   v3.9.2 replaces it with a TWO-ANCHOR AFFINE MAP. The Sesamo gait
 *   only ever commands the front knees at two logical points
 *   (x=0 plant, x=45 lift — verified by enumerating every L3/R3 write),
 *   so plant and lift targets can be set INDEPENDENTLY:
 *       local(x) = FK_PLANT + (FK_LIFT - FK_PLANT) * x / 45
 *       FK_PLANT = 80  → only the ~10° back-off actually needed to
 *                        clear the 90° chassis-strike depth, keeping
 *                        the front feet planted with real ground
 *                        pressure (front/rear mismatch 10°, not 30°)
 *       FK_LIFT  = 35  → full 45° Sesamo lift amplitude preserved,
 *                        so step clearance and stride length unchanged
 *   Servo travel stays within [35, 80] and never transits ≥90. Timing,
 *   waypoints, order, interpolation, and state machine untouched.
 *   Tuning lives in the two FK_* defines above mapSesamoToLocal().
 *
 *   v3.9 CHANGES (fix over v3.8):
 *
 *   FORWARD/BACKWARD/LEFT/RIGHT — SERVO FRAME TRANSLATION FIXED.
 *   v3.8's adapter did setServoR(ch, 180-a); setServoRaw then re-mirrors
 *   at write time: pulse(180-(180-a)) = pulse(a) — i.e. electrically
 *   IDENTICAL to v3.7's raw write. But the real problem was never (only)
 *   the mirror. The reference "Sesamo" angle values encode SESAMO's
 *   mechanical frame:
 *       Sesamo stand : hips 45/135, knees 0/180, R-values pre-mirrored
 *       This rig     : stand = logical 90 on EVERY joint, and
 *                      LOWER knee angle = MORE raised (lifted≈55,
 *                      planted≈105 — see the v3.6 notes)
 *   So Sesamo's "planted front knee" (L3=0) written raw drives this
 *   rig's knee past fully-raised. Each joint needs an OFFSET and (for
 *   front knees) a DIRECTION FLIP — derived by equating the two robots'
 *   stand poses and knee-lift conventions:
 *       (after un-baking Sesamo's hand mirror: logical = 180 - v)
 *       front hips  (L1/R1) : local = x + 45
 *       rear  hips  (L2/R2) : local = x - 45
 *       front knees (L3/R3) : v3.9.2 affine: FK_PLANT + (FK_LIFT-FK_PLANT)*x/45
 *       rear  knees (L4/R4) : local = x - 90
 *   Sanity: Sesamo stand → logical 90 everywhere = this rig's stand. ✓
 *           Sesamo knee lifts → logical 45 = raised band on this rig. ✓
 *   The mapped values are then dispatched through the proven
 *   setServoL/setServoR, so THIS hardware's mirroring convention — the
 *   one every pose has used correctly since v3 — is applied exactly
 *   once, at write time. The walk/turn waypoint sequences themselves
 *   remain a verbatim copy of the Sesamo reference (same waypoints,
 *   order, timing, cycles). Do NOT edit the numbers inside the walk
 *   functions — all hardware adaptation lives in setServoAngle().
 *
 *   ALSO: runStandPose() at the end of each stride burst now matches
 *   Sesamo exactly — an unconditional, NON-interpolated snap to stand
 *   (Sesamo has no interpolation anywhere).
 *
 *   HARDWARE VERIFICATION NOTE: the hip rows above are derived purely
 *   from the two stand poses, which cannot reveal hip rotation
 *   DIRECTION. If on first test the knees lift/plant correctly but the
 *   robot walks backward on "forward" (or turns opposite), flip the hip
 *   rows in mapSesamoToLocal() to 135-x (front) and 225-x (rear).
 *
 *  PCA9685 Channel Map
 *  -------------------
 *  CH0 = L1 — Front Left  Hip
 *  CH1 = L3 — Front Left  Knee
 *  CH2 = R1 — Front Right Hip   (mirrored)
 *  CH3 = R3 — Front Right Knee  (mirrored)
 *  CH4 = L2 — Rear  Left  Hip
 *  CH5 = L4 — Rear  Left  Knee
 *  CH6 = R2 — Rear  Right Hip   (mirrored)
 *  CH7 = R4 — Rear  Right Knee  (mirrored)
 *
 *  I2C Bus Split
 *  -------------
 *  Wire  (Bus 0) → D21 SDA, D22 SCL → PCA9685 (0x40)
 *  Wire1 (Bus 1) → D25 SDA, D26 SCL → SSD1306  (0x3C)
 * ============================================================
 */

#include <Wire.h>
#include <string.h>
#include <Adafruit_PWMServoDriver.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <WiFi.h>
#include <WebServer.h>

// ─── WiFi AP credentials ────────────────────────────────────
const char* AP_SSID     = "iSMART_BOT";
const char* AP_PASSWORD = "ismart123";

// ─── I2C pin definitions ────────────────────────────────────
#define PCA_SDA   21    // Bus 0 — PCA9685
#define PCA_SCL   22
#define OLED_SDA  25    // Bus 1 — SSD1306
#define OLED_SCL  26

// ─── PCA9685 on Wire (Bus 0) ────────────────────────────────
Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40, Wire);

#define SERVO_MIN  150
#define SERVO_MAX  600

#define L1_HIP    0
#define L3_KNEE   1
#define R1_HIP    2
#define R3_KNEE   3
#define L2_HIP    4
#define L4_KNEE   5
#define R2_HIP    6
#define R4_KNEE   7

// Short aliases matching the reference "Sesamo" walk sequence
// (R1,R2,R3,R4,L1,L2,L3,L4) — these map 1:1 onto the channel map above.
#define R1  R1_HIP
#define R2  R2_HIP
#define R3  R3_KNEE
#define R4  R4_KNEE
#define L1  L1_HIP
#define L2  L2_HIP
#define L3  L3_KNEE
#define L4  L4_KNEE

// ─── SSD1306 on Wire1 (Bus 1) ───────────────────────────────
#define OLED_WIDTH   128
#define OLED_HEIGHT   64
#define OLED_ADDR    0x3C
Adafruit_SSD1306 oled(OLED_WIDTH, OLED_HEIGHT, &Wire1, -1);

// ─── Web server ─────────────────────────────────────────────
WebServer server(80);

// ─── Timing tuning ───────────────────────────────────────────
// GAIT_STEP_MS / GAIT_INTERP_* only govern stand/rest transitions.
// Walking speed is controlled by frameDelay below.
#define GAIT_STEP_MS       280   // gate for stand/rest transitions
#define GAIT_INTERP_STEPS    6   // interpolation increments per stand/rest transition
#define GAIT_INTERP_DELAY   15   // ms between increments (STEPS*DELAY = transition time)

// ─── Walk sequence tuning ────────────────────────────────────
// Each direction is a multi-waypoint step sequence (6 waypoints per full
// stride) copied verbatim from the Sesamo reference. frameDelay is the
// pause between waypoints. To match the Sesamo robot's walking speed
// EXACTLY, set frameDelay and walkCycles to the same values the Sesamo
// main sketch defines for its frameDelay / walkCycles globals.
int frameDelay = 120;   // ms between each waypoint
int walkCycles = 5;     // full stride cycles per continuous call before re-checking

// ─── Runtime state ──────────────────────────────────────────
String        currentCmd     = "idle";
bool          restApplied    = false;   // v3.9.3: one-shot latch for "rest"
unsigned long lastStep       = 0;
unsigned long lastFaceUpdate = 0;
unsigned long lastBlink      = 0;
int           nextBlink      = 4000;

// ════════════════════════════════════════════════════════════
//  SERVO HELPERS  (with angle tracking for smooth interpolation)
// ════════════════════════════════════════════════════════════

int angleToPulse(int angle) {
  angle = constrain(angle, 0, 180);
  return map(angle, 0, 180, SERVO_MIN, SERVO_MAX);
}

// Which channels are "R" (mirrored) type — matches how the code calls
// setServoL() vs setServoR() for each channel throughout the file.
bool isRightCh[8] = { false, false, true, true, false, false, true, true };
//                     L1_HIP L3_KNEE R1_HIP R3_KNEE L2_HIP L4_KNEE R2_HIP R4_KNEE

// Tracks the last logical angle written to each channel (pre-mirroring),
// so gait transitions can interpolate FROM the real current position
// instead of jumping.
int curAngle[8] = { 90, 90, 90, 90, 90, 90, 90, 90 };

// v3.9.3: tracks whether a channel has received its first real pulse
// since boot, so the redundant-write filter below can never skip the
// initial drive of a servo.
bool servoDriven[8] = { false, false, false, false, false, false, false, false };

void setServoRaw(uint8_t ch, int angle) {
  angle = constrain(angle, 0, 180);
  // v3.9.3 OPTIMIZATION: skip the I2C transaction entirely when the
  // channel is already at this exact angle. The walk sequences and the
  // smooth interpolator frequently re-command unchanged positions
  // (e.g. R3=135 written again while already there, or the "rest" pose
  // re-applied every gate tick) — those used to cost a full PCA9685
  // write each. Positions and timing are unaffected: the servo is
  // already where it was told to be.
  if (servoDriven[ch] && curAngle[ch] == angle) return;
  servoDriven[ch] = true;
  curAngle[ch] = angle;
  int pulse = isRightCh[ch] ? angleToPulse(180 - angle) : angleToPulse(angle);
  pca.setPWM(ch, 0, pulse);
}

void setServoL(uint8_t ch, int angle) { setServoRaw(ch, angle); }
void setServoR(uint8_t ch, int angle) { setServoRaw(ch, angle); }

// ─── Sesamo → iSMART per-joint frame translation (v3.9.4) ─────
// Input x is a Sesamo LEFT-frame logical angle (R-side values are
// un-mirrored first in setServoAngle below).
//
// v3.9.4 FRONT-KNEE CALIBRATION — INDEPENDENT PER-SERVO ANCHORS:
//
// The gait drives each front knee through exactly two logical points:
//     x = 0   → PLANTED  (stance)      x = 45  → LIFTED (swing)
// v3.9.2 mapped BOTH knees through one shared anchor pair, assuming
// L3 and R3 are perfect mechanical mirrors. Real builds are not:
// horn teeth land a few degrees off and chassis clearance differs
// left vs right — so a band that is correct for L3 sits shifted for
// R3, making R3 plant shallower/deeper than L3, drag, or stall under
// load ("not uniform"). v3.9.4 gives EACH knee its own plant/lift
// anchors, expressed in PHYSICAL servo degrees (what you would
// measure on that servo's horn), plus a hard per-servo safety window
// that no tuning mistake can escape.
//
//   physical(x) = PLANT + (LIFT - PLANT) * x / 45      per servo
//
// L3 writes physical directly; R3's physical target is converted to
// the logical value (180 - physical) so the existing setServoR mirror
// reproduces it exactly — mirroring logic unchanged, applied once.
//
// DEFAULTS below start as the exact working v3.9.2 positions
// (L3: 80↔35, R3: 100↔145 physical) so behavior is identical until
// YOU trim R3. Both keep the full 45° Sesamo amplitude.
//
// ── TUNING R3 (change 5° at a time, re-test forward walk): ──
//  • right foot plants too shallow / slips / robot veers  →
//        move R3_PLANT_PHY toward R3_MIN_PHY (deeper plant)
//  • right knee digs in / buzzes / stalls at plant        →
//        move R3_PLANT_PHY away from R3_MIN_PHY (e.g. 110, 120)
//  • right foot lifts lower than left during swing        →
//        raise R3_LIFT_PHY
// Mirror-image rules apply to L3. If no trim fixes R3, suspect the
// hardware: loose horn screw, stripped horn spline, weak/browning-out
// servo — code cannot fix those.
//
// Front knee L3 (physical degrees on the L3 servo):
#define L3_PLANT_PHY   80   // stance — deeper = larger (90 = strike)
#define L3_LIFT_PHY    35   // swing  — smaller = higher lift
// Front knee R3 (physical degrees on the R3 servo — mirrored side):
#define R3_PLANT_PHY  100   // stance — deeper = SMALLER (90 = strike)
#define R3_LIFT_PHY   145   // swing  — larger = higher lift
//
// Hard safety windows — enforced on every walk write, so no tuning
// value can command a knee into the chassis-strike region (≈90 on
// both sides) or past a useful lift:
#define L3_MIN_PHY  20
#define L3_MAX_PHY  88     // stops 2° shy of L3's 90° strike depth
#define R3_MIN_PHY  92     // stops 2° shy of R3's 90° strike depth
#define R3_MAX_PHY 160

int mapSesamoToLocal(uint8_t ch, int x) {
  switch (ch) {
    case L1_HIP:  case R1_HIP:   return x + 45;   // front hips   (unchanged)
    case L2_HIP:  case R2_HIP:   return x - 45;   // rear hips    (unchanged)
    case L3_KNEE: {                               // front-left knee (v3.9.4)
      int phy = L3_PLANT_PHY + ((L3_LIFT_PHY - L3_PLANT_PHY) * x) / 45;
      return constrain(phy, L3_MIN_PHY, L3_MAX_PHY);          // local == physical (left side)
    }
    case R3_KNEE: {                               // front-right knee (v3.9.4)
      int phy = R3_PLANT_PHY + ((R3_LIFT_PHY - R3_PLANT_PHY) * x) / 45;
      phy = constrain(phy, R3_MIN_PHY, R3_MAX_PHY);
      return 180 - phy;   // convert to logical: setServoR's mirror restores physical exactly
    }
    case L4_KNEE: case R4_KNEE:  return x - 90;   // rear knees   (unchanged)
  }
  return x;
}

// Adapter used ONLY by the ported Sesamo walk/turn sequences.
// Step 1: un-bake Sesamo's hand-mirrored R-side values (pairs sum to
//         180, e.g. R3=135 ↔ L3=45) back into the left/logical frame:
//         logical = 180 - v.
// Step 2: translate Sesamo's mechanical frame into this rig's frame
//         (offsets + knee direction — mapSesamoToLocal above).
// Step 3: dispatch through the proven setServoL/setServoR so THIS
//         hardware's mirroring convention — the one every pose has used
//         correctly since v3 — is applied exactly once, at write time.
void setServoAngle(uint8_t ch, int angle) {
  angle = constrain(angle, 0, 180);
  int logical = isRightCh[ch] ? (180 - angle) : angle;             // step 1
  int local   = constrain(mapSesamoToLocal(ch, logical), 0, 180);  // step 2
  if (isRightCh[ch]) setServoR(ch, local);                         // step 3
else setServoL(ch, local); 
}

// ════════════════════════════════════════════════════════════
//  NON-BLOCKING DELAY — keeps WiFi alive during waits
// ════════════════════════════════════════════════════════════

void pressingCheck(int ms) {
  unsigned long start = millis();
  while (millis() - start < (unsigned long)ms) {   // v3.9.3: unsigned-safe compare
    server.handleClient();
    delay(5);
  }
}

// Direction-aware version used by the walk sequence: returns false the
// MOMENT currentCmd stops matching "dir" (button released / a different
// direction pressed), so a stride can abort mid-step instead of always
// finishing its full waypoint queue first.
bool pressingCheck(const char* dir, int ms) {
  unsigned long start = millis();
  while (millis() - start < (unsigned long)ms) {
    server.handleClient();
    if (currentCmd != dir) return false;
    delay(5);
  }
  return true;
}

// ════════════════════════════════════════════════════════════
//  SMOOTH MULTI-SERVO INTERPOLATION
//  Used only by stand/rest transitions and pose endings — the walk
//  engine itself never interpolates, exactly like the Sesamo reference.
// ════════════════════════════════════════════════════════════

void moveServosSmooth(int target[8]) {
  int start[8];
  for (int i = 0; i < 8; i++) start[i] = curAngle[i];
  for (int s = 1; s <= GAIT_INTERP_STEPS; s++) {
    for (int ch = 0; ch < 8; ch++) {
      int a = start[ch] + (target[ch] - start[ch]) * s / GAIT_INTERP_STEPS;
      setServoRaw(ch, a);
    }
    pressingCheck(GAIT_INTERP_DELAY);
  }
}

// ════════════════════════════════════════════════════════════
//  POSES — base
// ════════════════════════════════════════════════════════════

// Instant snap — used at power-up and at the end of each walk burst
// (the Sesamo reference snaps to stand, it never interpolates).
void poseStand() {
  setServoL(L1_HIP, 90);  setServoL(L3_KNEE, 90);
  setServoR(R1_HIP, 90);  setServoR(R3_KNEE, 90);
  setServoL(L2_HIP, 90);  setServoL(L4_KNEE, 90);
  setServoR(R2_HIP, 90);  setServoR(R4_KNEE, 90);
}

// Smooth versions — used during normal operation so transitions
// (stop / stand / rest / end of any pose animation) ease instead of snap.
void poseStandSmooth() {
  int target[8] = { 90, 90, 90, 90, 90, 90, 90, 90 };
  moveServosSmooth(target);
}

void poseRestSmooth() {
  int target[8];
  target[L1_HIP] = 90;  target[L3_KNEE] = 122;
  target[R1_HIP] = 90;  target[R3_KNEE] = 130;
  target[L2_HIP] = 90;  target[L4_KNEE] = 50;
  target[R2_HIP] = 90;  target[R4_KNEE] = 50;
  moveServosSmooth(target);
}

// ════════════════════════════════════════════════════════════
//  GAIT ENGINE v3 — verbatim Sesamo sequence, correctly framed
//
//  The waypoint values, write order, frameDelay gates, walkCycles
//  structure and abort semantics below are copied 1:1 from the Sesamo
//  reference (runWalkPose / runWalkBackward / runTurnLeft /
//  runTurnRight). Do NOT edit these numbers — all hardware adaptation
//  happens inside setServoAngle() above.
// ════════════════════════════════════════════════════════════

void drawFaceWalk();   // defined in the OLED section below

// Adapter for the reference project's face-trigger call — only "walk"
// is used here; a single draw is enough since the OLED holds the frame
// for as long as the blocking walk sequence runs.
#define FACE_ANIM_ONCE 0
void setFaceWithMode(const char* mode, int animMode) {
  if (strcmp(mode, "walk") == 0) drawFaceWalk();
}

// Sesamo ends every walk/turn burst with runStandPose(1): an immediate,
// NON-interpolated snap to its stand pose, executed unconditionally —
// even mid-hold between bursts. Reproduced here exactly. Translated
// through the adapter, Sesamo's stand lands on this rig's all-90 stand,
// so the stop-walking pose is identical too.
// v3.9.3: parameter is const char* — the four "forward"/"backward"/
// "left"/"right" call sites no longer construct a temporary String
// (heap allocation) at the end of every stride burst.
void runStandPose(const char* justRanDir) {
  (void)justRanDir;   // kept so existing call sites don't change
  setServoAngle(R1, 135); setServoAngle(R2, 45);
  setServoAngle(L1, 45);  setServoAngle(L2, 135);
  setServoAngle(R4, 0);   setServoAngle(R3, 180);
  setServoAngle(L3, 0);   setServoAngle(L4, 180);
  if (currentCmd == "stop") currentCmd = "idle";
}

void runWalkPose() {
  Serial.println(F("WALK FWD"));
  setFaceWithMode("walk", FACE_ANIM_ONCE);
  // Initial Step
  setServoAngle(R3, 135); setServoAngle(L3, 45);
  setServoAngle(R2, 100); setServoAngle(L1, 25);
  if (!pressingCheck("forward", frameDelay)) return;

  for (int i = 0; i < walkCycles; i++) {
    setServoAngle(R3, 135); setServoAngle(L3, 0);
    if (!pressingCheck("forward", frameDelay)) return;
    setServoAngle(L4, 135); setServoAngle(L2, 90);
    setServoAngle(R4, 0);   setServoAngle(R1, 180);
    if (!pressingCheck("forward", frameDelay)) return;
    setServoAngle(R2, 45);  setServoAngle(L1, 90);
    if (!pressingCheck("forward", frameDelay)) return;
    setServoAngle(R4, 45);  setServoAngle(L4, 180);
    if (!pressingCheck("forward", frameDelay)) return;
    setServoAngle(R3, 180); setServoAngle(L3, 45);
    setServoAngle(R2, 90);  setServoAngle(L1, 0);
    if (!pressingCheck("forward", frameDelay)) return;
    setServoAngle(L2, 135); setServoAngle(R1, 90);
    if (!pressingCheck("forward", frameDelay)) return;
  }
  runStandPose("forward");
}

// Logic reversed from Walk — verbatim from Sesamo (note: no initial
// step here, only the leading pressingCheck, exactly as in the reference)
void runWalkBackward() {
  Serial.println(F("WALK BACK"));
  setFaceWithMode("walk", FACE_ANIM_ONCE);
  if (!pressingCheck("backward", frameDelay)) return;

  for (int i = 0; i < walkCycles; i++) {
    setServoAngle(R3, 135); setServoAngle(L3, 0);
    if (!pressingCheck("backward", frameDelay)) return;
    setServoAngle(L4, 135); setServoAngle(L2, 135);
    setServoAngle(R4, 0);   setServoAngle(R1, 90);
    if (!pressingCheck("backward", frameDelay)) return;
    setServoAngle(R2, 90);  setServoAngle(L1, 0);
    if (!pressingCheck("backward", frameDelay)) return;
    setServoAngle(R4, 45);  setServoAngle(L4, 180);
    if (!pressingCheck("backward", frameDelay)) return;
    setServoAngle(R3, 180); setServoAngle(L3, 45);
    setServoAngle(R2, 45);  setServoAngle(L1, 90);
    if (!pressingCheck("backward", frameDelay)) return;
    setServoAngle(L2, 90);  setServoAngle(R1, 180);
    if (!pressingCheck("backward", frameDelay)) return;
  }
  runStandPose("backward");
}

// Simple turn logic — verbatim from Sesamo
void runTurnLeft() {
  Serial.println(F("TURN LEFT"));
  setFaceWithMode("walk", FACE_ANIM_ONCE);
  for (int i = 0; i < walkCycles; i++) {
    // legset 1 (R1 L2)
    setServoAngle(R3, 135); setServoAngle(L4, 135);
    if (!pressingCheck("left", frameDelay)) return;
    setServoAngle(R1, 180); setServoAngle(L2, 180);
    if (!pressingCheck("left", frameDelay)) return;
    setServoAngle(R3, 180); setServoAngle(L4, 180);
    if (!pressingCheck("left", frameDelay)) return;
    setServoAngle(R1, 135); setServoAngle(L2, 135);
    if (!pressingCheck("left", frameDelay)) return;
    // legset 2 (R2 L1)
    setServoAngle(R4, 45);  setServoAngle(L3, 45);
    if (!pressingCheck("left", frameDelay)) return;
    setServoAngle(R2, 90);  setServoAngle(L1, 90);
    if (!pressingCheck("left", frameDelay)) return;
    setServoAngle(R4, 0);   setServoAngle(L3, 0);
    if (!pressingCheck("left", frameDelay)) return;
    setServoAngle(R2, 45);  setServoAngle(L1, 45);
    if (!pressingCheck("left", frameDelay)) return;
  }
  runStandPose("left");
}

void runTurnRight() {
  Serial.println(F("TURN RIGHT"));
  setFaceWithMode("walk", FACE_ANIM_ONCE);
  for (int i = 0; i < walkCycles; i++) {
    // legset 2 (R2 L1)
    setServoAngle(R4, 45);  setServoAngle(L3, 45);
    if (!pressingCheck("right", frameDelay)) return;
    setServoAngle(R2, 0);   setServoAngle(L1, 0);
    if (!pressingCheck("right", frameDelay)) return;
    setServoAngle(R4, 0);   setServoAngle(L3, 0);
    if (!pressingCheck("right", frameDelay)) return;
    setServoAngle(R2, 45);  setServoAngle(L1, 45);
    if (!pressingCheck("right", frameDelay)) return;
    // legset 1 (R1 L2)
    setServoAngle(R3, 135); setServoAngle(L4, 135);
    if (!pressingCheck("right", frameDelay)) return;
    setServoAngle(R1, 90);  setServoAngle(L2, 90);
    if (!pressingCheck("right", frameDelay)) return;
    setServoAngle(R3, 180); setServoAngle(L4, 180);
    if (!pressingCheck("right", frameDelay)) return;
    setServoAngle(R1, 135); setServoAngle(L2, 135);
    if (!pressingCheck("right", frameDelay)) return;
  }
  runStandPose("right");
}

// ════════════════════════════════════════════════════════════
//  FACE FORWARD DECLARATIONS
// ════════════════════════════════════════════════════════════
void drawFaceStand();  void drawFaceWave();   void drawFaceDance();
void drawFaceSwim();   void drawFacePoint();  void drawFacePushup();
void drawFaceBow();    void drawFaceCute();   void drawFaceFreaky();
void drawFaceWorm();   void drawFaceShake();  void drawFaceShrug();
void drawFaceDead();   void drawFaceCrab();   void drawFaceRest();

// ════════════════════════════════════════════════════════════
//  ANIMATIONS — original two, wave PORTED FROM SESAMO (v3.9.5)
// ════════════════════════════════════════════════════════════

// ─── WAVE (v3.9.5) — ported from the Sesamo runWavePose() ──────
// Reference sequence: stand → 200ms → weight-shift pose
// (R4=80, L3=180, L2=90, R1=100) → 200ms → paw fully up → 300ms →
// 4× wag (up 300ms / mid 300ms) → stand.
//
// Sesamo waves with the FRONT-LEFT leg (L3). Its L3=180 lies far
// outside the walk band the mapSesamoToLocal() affine is anchored on
// (walk uses only x=0/45), so this pose — like every other iSMART
// pose — writes native setServoL/setServoR angles, with each Sesamo
// value translated through the SAME per-joint frame rules the walk
// engine uses:
//   R4=80  → logical 100 → rear-knee (x-90)  → 10 phy (softened to 15)
//   L2=90  → logical  90 → rear-hip  (x-45)  → 45
//   R1=100 → logical  80 → front-hip (x+45)  → 125
//   L3     → wave band below (lower = more raised on this rig)
//
// Wave band, PHYSICAL degrees on L3 (plant ≈ L3_PLANT_PHY = 80):
// Sesamo wags 180↔100 out of its 0..180 span; scaled onto this rig's
// plant→full-up range (80→15) that is up=15, mid=44 (~45).
#define WAVE_L3_UP    15   // paw fully raised
#define WAVE_L3_DOWN  45   // wag mid position — stays well above plant
#define WAVE_R4_TUCK  15   // rear-right tuck (Sesamo 80° raise ≈ 10; 15 = margin)

void doWave() {
  drawFaceWave();                  // Sesamo: setFaceWithMode("wave", ONCE)

  poseStand();                     // Sesamo: runStandPose(0) — snap to stand
  pressingCheck(200);              // Sesamo: delayWithFace(200)

  // Weight-shift + raise the front-left paw (Sesamo's 4-servo setup)
  setServoR(R4_KNEE, WAVE_R4_TUCK);   // Sesamo R4=80
  setServoL(L3_KNEE, WAVE_L3_UP);     // Sesamo L3=180
  setServoL(L2_HIP,  45);             // Sesamo L2=90
  setServoR(R1_HIP,  125);            // Sesamo R1=100
  pressingCheck(200);

  setServoL(L3_KNEE, WAVE_L3_UP);     // Sesamo re-asserts L3=180
  pressingCheck(300);                 // (redundant-write filter skips the I2C)

  for (int i = 0; i < 4; i++) {       // Sesamo: 4 wags, 300/300 ms
    setServoL(L3_KNEE, WAVE_L3_UP);
    pressingCheck(300);
    setServoL(L3_KNEE, WAVE_L3_DOWN);
    pressingCheck(300);
  }

  poseStandSmooth();                  // Sesamo: runStandPose(1)
  currentCmd = "idle";
}

void doDance() {
  drawFaceDance();
  for (int rep = 0; rep < 10; rep++) {
    setServoL(L3_KNEE,  75); setServoL(L4_KNEE,  75);
    setServoR(R3_KNEE, 115); setServoR(R4_KNEE, 115);
    pressingCheck(220);
    setServoL(L3_KNEE, 115); setServoL(L4_KNEE, 115);
    setServoR(R3_KNEE,  75); setServoR(R4_KNEE,  75);
    pressingCheck(220);
  }
  poseStandSmooth();
  currentCmd = "idle";
}

// ════════════════════════════════════════════════════════════
//  ANIMATIONS — new poses (each shows its face immediately)
// ════════════════════════════════════════════════════════════

void doSwim() {
  drawFaceSwim();
  for (int rep = 0; rep < 6; rep++) {
    setServoL(L1_HIP, 60);  setServoL(L3_KNEE, 70);
    setServoR(R1_HIP, 120); setServoR(R3_KNEE, 110);
    pressingCheck(260);
    setServoL(L1_HIP, 120); setServoL(L3_KNEE, 110);
    setServoR(R1_HIP, 60);  setServoR(R3_KNEE, 70);
    pressingCheck(260);
  }
  poseStandSmooth();
  currentCmd = "idle";
}

void doPoint() {
  drawFacePoint();
  setServoR(R1_HIP, 40);
  setServoR(R3_KNEE, 100);
  pressingCheck(1200);
  poseStandSmooth();
  currentCmd = "idle";
}

void doPushup() {
  drawFacePushup();
  for (int rep = 0; rep < 5; rep++) {
    setServoL(L1_HIP, 90); setServoL(L3_KNEE, 60);
    setServoR(R1_HIP, 90); setServoR(R3_KNEE, 60);
    pressingCheck(300);
    setServoL(L3_KNEE, 100);
    setServoR(R3_KNEE, 100);
    pressingCheck(300);
  }
  poseStandSmooth();
  currentCmd = "idle";
}

void doBow() {
  drawFaceBow();
  setServoL(L1_HIP, 90); setServoL(L3_KNEE, 145);
  setServoR(R1_HIP, 90); setServoR(R3_KNEE, 145);
  setServoL(L2_HIP, 90); setServoL(L4_KNEE, 90);
  setServoR(R2_HIP, 90); setServoR(R4_KNEE, 90);
  pressingCheck(1500);
  poseStandSmooth();
  currentCmd = "idle";
}

void doCute() {
  drawFaceCute();
  for (int i = 0; i < 3; i++) {
    setServoL(L1_HIP, 80); setServoR(R1_HIP, 100);
    pressingCheck(300);
    setServoL(L1_HIP, 100); setServoR(R1_HIP, 80);
    pressingCheck(300);
  }
  poseStandSmooth();
  currentCmd = "idle";
}

void doFreaky() {
  drawFaceFreaky();
  for (int i = 0; i < 8; i++) {
    setServoL(L1_HIP, random(60, 120)); setServoL(L3_KNEE, random(70, 120));
    setServoR(R1_HIP, random(60, 120)); setServoR(R3_KNEE, random(70, 120));
    setServoL(L2_HIP, random(60, 120)); setServoL(L4_KNEE, random(70, 120));
    setServoR(R2_HIP, random(60, 120)); setServoR(R4_KNEE, random(70, 120));
    pressingCheck(90);
  }
  poseStandSmooth();
  currentCmd = "idle";
}

void doWorm() {
  drawFaceWorm();
  for (int rep = 0; rep < 4; rep++) {
    setServoL(L1_HIP, 70);  setServoL(L3_KNEE, 60);
    setServoR(R1_HIP, 110); setServoR(R3_KNEE, 60);
    setServoL(L2_HIP, 110); setServoL(L4_KNEE, 110);
    setServoR(R2_HIP, 70);  setServoR(R4_KNEE, 110);
    pressingCheck(320);
    setServoL(L1_HIP, 110); setServoL(L3_KNEE, 110);
    setServoR(R1_HIP, 70);  setServoR(R3_KNEE, 110);
    setServoL(L2_HIP, 70);  setServoL(L4_KNEE, 60);
    setServoR(R2_HIP, 110); setServoR(R4_KNEE, 60);
    pressingCheck(320);
  }
  poseStandSmooth();
  currentCmd = "idle";
}

void doShake() {
  drawFaceShake();
  setServoR(R1_HIP, 60);
  setServoR(R3_KNEE, 60);
  pressingCheck(300);
  for (int i = 0; i < 5; i++) {
    setServoR(R1_HIP, 45);
    pressingCheck(150);
    setServoR(R1_HIP, 75);
    pressingCheck(150);
  }
  setServoR(R1_HIP, 90);
  setServoR(R3_KNEE, 90);
  pressingCheck(200);
  poseStandSmooth();
  currentCmd = "idle";
}

void doShrug() {
  drawFaceShrug();
  for (int i = 0; i < 3; i++) {
    setServoL(L1_HIP, 90); setServoL(L3_KNEE, 60);
    setServoR(R1_HIP, 90); setServoR(R3_KNEE, 60);
    pressingCheck(280);
    setServoL(L3_KNEE, 90);
    setServoR(R3_KNEE, 90);
    pressingCheck(280);
  }
  poseStandSmooth();
  currentCmd = "idle";
}

void doDead() {
  drawFaceDead();
  setServoL(L1_HIP, 40);  setServoL(L3_KNEE, 150);
  setServoR(R1_HIP, 140); setServoR(R3_KNEE, 150);
  setServoL(L2_HIP, 140); setServoL(L4_KNEE, 20);
  setServoR(R2_HIP, 40);  setServoR(R4_KNEE, 20);
  pressingCheck(2000);
  poseStandSmooth();
  currentCmd = "idle";
}

void doCrab() {
  drawFaceCrab();
  for (int rep = 0; rep < 5; rep++) {
    setServoL(L1_HIP, 60);  setServoL(L2_HIP, 60);
    setServoR(R1_HIP, 60);  setServoR(R2_HIP, 60);
    setServoL(L3_KNEE, 70); setServoR(R4_KNEE, 70);
    pressingCheck(260);
    setServoL(L1_HIP, 120); setServoL(L2_HIP, 120);
    setServoR(R1_HIP, 120); setServoR(R2_HIP, 120);
    setServoL(L3_KNEE, 90); setServoR(R4_KNEE, 90);
    pressingCheck(260);
  }
  poseStandSmooth();
  currentCmd = "idle";
}

// ════════════════════════════════════════════════════════════
//  OLED FACE RENDERER — base
// ════════════════════════════════════════════════════════════

#define EYE_L_X  38
#define EYE_R_X  90
#define EYE_Y    28
#define EYE_W    20
#define EYE_H    22

void drawEye(int cx, int cy, int w, int h, bool blink) {
  if (blink) {
    oled.drawFastHLine(cx - w/2, cy, w, SSD1306_WHITE);
    return;
  }
  oled.fillRoundRect(cx - w/2, cy - h/2, w, h, 5, SSD1306_WHITE);
  oled.fillRect(cx - 2, cy - 3, 5, 7, SSD1306_BLACK);
}

void drawMouthSmile() {
  oled.drawLine(50, 52, 58, 57, SSD1306_WHITE);
  oled.drawLine(58, 57, 70, 57, SSD1306_WHITE);
  oled.drawLine(70, 57, 78, 52, SSD1306_WHITE);
}

void drawFaceIdle(bool blink) {
  oled.clearDisplay();
  drawEye(EYE_L_X, EYE_Y, EYE_W, EYE_H, blink);
  drawEye(EYE_R_X, EYE_Y, EYE_W, EYE_H, blink);
  drawMouthSmile();
  oled.display();
}

void drawFaceWalk() {
  oled.clearDisplay();
  drawEye(EYE_L_X, EYE_Y, EYE_W, EYE_H - 4, false);
  drawEye(EYE_R_X, EYE_Y, EYE_W, EYE_H - 4, false);
  oled.drawLine(EYE_L_X - 9, EYE_Y - 14, EYE_L_X + 5, EYE_Y - 9, SSD1306_WHITE);
  oled.drawLine(EYE_R_X - 5, EYE_Y - 9,  EYE_R_X + 9, EYE_Y - 14, SSD1306_WHITE);
  oled.drawFastHLine(50, 54, 28, SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(36, 57);
  if      (currentCmd == "forward")  oled.print("  FWD");
  else if (currentCmd == "backward") oled.print("  REV");
  else if (currentCmd == "left")     oled.print(" LEFT");
  else if (currentCmd == "right")    oled.print("RIGHT");
  oled.display();
}

void drawFaceRest() {
  oled.clearDisplay();
  oled.drawFastHLine(EYE_L_X - EYE_W/2, EYE_Y + 3, EYE_W, SSD1306_WHITE);
  oled.drawFastHLine(EYE_R_X - EYE_W/2, EYE_Y + 3, EYE_W, SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(100, 10); oled.print("z");
  oled.setCursor(107,  5); oled.print("z");
  oled.setCursor(114,  1); oled.print("Z");
  drawMouthSmile();
  oled.display();
}

void drawFaceIP(String ip) {
  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(10,  2); oled.print("iSMART BOT v3.9.5");
  oled.drawFastHLine(0, 14, 128, SSD1306_WHITE);
  oled.setCursor(5,  20); oled.print("WiFi: iSMART_BOT");
  oled.setCursor(5,  34); oled.print("IP: " + ip);
  oled.setCursor(5,  48); oled.print("Open in browser!");
  oled.display();
}

// ════════════════════════════════════════════════════════════
//  OLED FACE RENDERER — new expressions (one per new pose)
// ════════════════════════════════════════════════════════════

void drawFaceStand() {
  oled.clearDisplay();
  drawEye(EYE_L_X, EYE_Y, EYE_W, EYE_H, false);
  drawEye(EYE_R_X, EYE_Y, EYE_W, EYE_H, false);
  oled.drawFastHLine(54, 55, 20, SSD1306_WHITE);
  oled.display();
}

void drawFaceWave() {
  oled.clearDisplay();
  oled.drawLine(EYE_L_X - 9, EYE_Y + 2, EYE_L_X,     EYE_Y - 8, SSD1306_WHITE);
  oled.drawLine(EYE_L_X,     EYE_Y - 8, EYE_L_X + 9, EYE_Y + 2, SSD1306_WHITE);
  oled.drawLine(EYE_R_X - 9, EYE_Y + 2, EYE_R_X,     EYE_Y - 8, SSD1306_WHITE);
  oled.drawLine(EYE_R_X,     EYE_Y - 8, EYE_R_X + 9, EYE_Y + 2, SSD1306_WHITE);
  oled.fillRoundRect(50, 48, 28, 12, 4, SSD1306_WHITE);
  oled.display();
}

void drawFaceDance() {
  oled.clearDisplay();
  drawEye(EYE_L_X, EYE_Y, EYE_W - 4, EYE_H - 4, false);
  drawEye(EYE_R_X, EYE_Y, EYE_W - 4, EYE_H - 4, false);
  oled.fillCircle(50, 55, 4, SSD1306_WHITE);
  oled.fillCircle(78, 55, 4, SSD1306_WHITE);
  oled.display();
}

void drawFaceSwim() {
  oled.clearDisplay();
  oled.drawFastHLine(EYE_L_X - EYE_W/2, EYE_Y, EYE_W, SSD1306_WHITE);
  oled.drawFastHLine(EYE_R_X - EYE_W/2, EYE_Y, EYE_W, SSD1306_WHITE);
  for (int x = 44; x < 84; x += 8) {
    oled.drawLine(x, 55, x + 4, 51, SSD1306_WHITE);
    oled.drawLine(x + 4, 51, x + 8, 55, SSD1306_WHITE);
  }
  oled.display();
}

void drawFacePoint() {
  oled.clearDisplay();
  oled.fillRoundRect(EYE_L_X - EYE_W/2, EYE_Y - EYE_H/2, EYE_W, EYE_H, 5, SSD1306_WHITE);
  oled.fillRoundRect(EYE_R_X - EYE_W/2, EYE_Y - EYE_H/2, EYE_W, EYE_H, 5, SSD1306_WHITE);
  oled.fillRect(EYE_L_X + 4, EYE_Y - 3, 5, 7, SSD1306_BLACK);
  oled.fillRect(EYE_R_X + 4, EYE_Y - 3, 5, 7, SSD1306_BLACK);
  oled.drawFastHLine(58, 55, 12, SSD1306_WHITE);
  oled.display();
}

void drawFacePushup() {
  oled.clearDisplay();
  oled.drawLine(EYE_L_X - 10, EYE_Y - 8, EYE_L_X + 10, EYE_Y - 2, SSD1306_WHITE);
  oled.drawLine(EYE_R_X - 10, EYE_Y - 2, EYE_R_X + 10, EYE_Y - 8, SSD1306_WHITE);
  oled.fillRoundRect(EYE_L_X - EYE_W/2, EYE_Y, EYE_W, 10, 3, SSD1306_WHITE);
  oled.fillRoundRect(EYE_R_X - EYE_W/2, EYE_Y, EYE_W, 10, 3, SSD1306_WHITE);
  oled.drawFastHLine(52, 55, 24, SSD1306_WHITE);
  oled.display();
}

void drawFaceBow() {
  oled.clearDisplay();
  oled.fillCircle(EYE_L_X, EYE_Y, 10, SSD1306_WHITE);
  oled.fillCircle(EYE_R_X, EYE_Y, 10, SSD1306_WHITE);
  oled.fillCircle(EYE_L_X, EYE_Y, 4, SSD1306_BLACK);
  oled.fillCircle(EYE_R_X, EYE_Y, 4, SSD1306_BLACK);
  oled.fillRoundRect(50, 48, 28, 14, 5, SSD1306_WHITE);
  oled.display();
}

void drawFaceCute() {
  oled.clearDisplay();
  oled.fillCircle(EYE_L_X - 4, EYE_Y - 2, 5, SSD1306_WHITE);
  oled.fillCircle(EYE_L_X + 4, EYE_Y - 2, 5, SSD1306_WHITE);
  oled.fillTriangle(EYE_L_X - 9, EYE_Y, EYE_L_X + 9, EYE_Y, EYE_L_X, EYE_Y + 10, SSD1306_WHITE);
  oled.fillCircle(EYE_R_X - 4, EYE_Y - 2, 5, SSD1306_WHITE);
  oled.fillCircle(EYE_R_X + 4, EYE_Y - 2, 5, SSD1306_WHITE);
  oled.fillTriangle(EYE_R_X - 9, EYE_Y, EYE_R_X + 9, EYE_Y, EYE_R_X, EYE_Y + 10, SSD1306_WHITE);
  oled.drawLine(58, 55, 64, 58, SSD1306_WHITE);
  oled.drawLine(64, 58, 70, 55, SSD1306_WHITE);
  oled.display();
}

void drawFaceFreaky() {
  oled.clearDisplay();
  oled.fillRect(EYE_L_X - 8, EYE_Y - 10, 16, 20, SSD1306_WHITE);
  oled.fillCircle(EYE_R_X, EYE_Y, 11, SSD1306_WHITE);
  oled.fillCircle(EYE_R_X + random(-2,2), EYE_Y + random(-2,2), 3, SSD1306_BLACK);
  int mx = 46;
  for (int i = 0; i < 5; i++) {
    oled.drawLine(mx, 52, mx + 4, 58, SSD1306_WHITE);
    oled.drawLine(mx + 4, 58, mx + 8, 52, SSD1306_WHITE);
    mx += 8;
  }
  oled.display();
}

void drawFaceWorm() {
  oled.clearDisplay();
  oled.fillRoundRect(EYE_L_X - EYE_W/2, EYE_Y - 4, EYE_W, 8, 3, SSD1306_WHITE);
  oled.fillRoundRect(EYE_R_X - EYE_W/2, EYE_Y - 4, EYE_W, 8, 3, SSD1306_WHITE);
  oled.drawLine(44, 54, 54, 58, SSD1306_WHITE);
  oled.drawLine(54, 58, 64, 54, SSD1306_WHITE);
  oled.drawLine(64, 54, 74, 58, SSD1306_WHITE);
  oled.drawLine(74, 58, 84, 54, SSD1306_WHITE);
  oled.display();
}

void drawFaceShake() {
  oled.clearDisplay();
  drawEye(EYE_L_X, EYE_Y, EYE_W, EYE_H, false);
  oled.drawFastHLine(EYE_R_X - EYE_W/2, EYE_Y, EYE_W, SSD1306_WHITE);
  drawMouthSmile();
  oled.display();
}

void drawFaceShrug() {
  oled.clearDisplay();
  oled.drawFastHLine(EYE_L_X - EYE_W/2, EYE_Y, EYE_W, SSD1306_WHITE);
  oled.drawFastHLine(EYE_R_X - EYE_W/2, EYE_Y, EYE_W, SSD1306_WHITE);
  oled.drawFastHLine(58, 55, 12, SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(56, 6); oled.print("?");
  oled.display();
}

void drawFaceDead() {
  oled.clearDisplay();
  oled.drawLine(EYE_L_X - 8, EYE_Y - 8, EYE_L_X + 8, EYE_Y + 8, SSD1306_WHITE);
  oled.drawLine(EYE_L_X - 8, EYE_Y + 8, EYE_L_X + 8, EYE_Y - 8, SSD1306_WHITE);
  oled.drawLine(EYE_R_X - 8, EYE_Y - 8, EYE_R_X + 8, EYE_Y + 8, SSD1306_WHITE);
  oled.drawLine(EYE_R_X - 8, EYE_Y + 8, EYE_R_X + 8, EYE_Y - 8, SSD1306_WHITE);
  oled.drawFastHLine(54, 55, 20, SSD1306_WHITE);
  oled.display();
}

void drawFaceCrab() {
  oled.clearDisplay();
  drawEye(EYE_L_X + 4, EYE_Y, EYE_W, EYE_H, false);
  drawEye(EYE_R_X + 4, EYE_Y, EYE_W, EYE_H, false);
  oled.drawLine(60, 57, 82, 52, SSD1306_WHITE);
  oled.display();
}

// Random idle blink (Sesamo-style double blink)
void updateIdleBlink() {
  if (currentCmd != "idle") return;
  if (millis() - lastBlink < (unsigned long)nextBlink) return;

  drawFaceIdle(true);           // close eyes
  delay(120);
  drawFaceIdle(false);          // open eyes

  if (random(10) < 3) {         // 30% double-blink
    delay(180);
    drawFaceIdle(true);
    delay(120);
    drawFaceIdle(false);
  }
  lastBlink  = millis();
  nextBlink  = random(3000, 7000);
}

// ════════════════════════════════════════════════════════════
//  WEB UI
// ════════════════════════════════════════════════════════════

const char WEB_PAGE[] PROGMEM = R"rawhtml(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
<title>iSMART BOT</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    background: #0d0d0d; color: #e0e0e0;
    font-family: 'Segoe UI', sans-serif;
    display: flex; flex-direction: column; align-items: center;
    min-height: 100vh; padding: 20px;
  }
  h1 { font-size: 1.4rem; letter-spacing: 3px; color: #00e5ff; margin-bottom: 4px; }
  .subtitle { font-size: 0.72rem; color: #555; margin-bottom: 24px; }
  .status-bar {
    background: #1a1a1a; border: 1px solid #222; border-radius: 8px;
    padding: 8px 20px; font-size: 0.8rem; color: #aaa;
    margin-bottom: 24px; min-width: 220px; text-align: center;
  }
  .status-bar span { color: #00e5ff; font-weight: 600; }
  .dpad {
    display: grid; grid-template-columns: repeat(3, 76px);
    grid-template-rows: repeat(3, 76px); gap: 8px; margin-bottom: 24px;
  }
  .btn {
    background: #1a1a1a; border: 1px solid #333; border-radius: 14px;
    color: #e0e0e0; font-size: 1.5rem; cursor: pointer;
    display: flex; align-items: center; justify-content: center;
    transition: background .15s, border-color .15s;
    -webkit-tap-highlight-color: transparent; user-select: none;
  }
  .btn:active { background: #003d44; border-color: #00e5ff; color: #00e5ff; }
  .btn-stop { background: #200808; border-color: #400; font-size: 0.9rem; letter-spacing: 1px; color: #ff4444; }
  .btn-stop:active { background: #500; border-color: #ff4444; }
  .extras {
    display: grid; grid-template-columns: repeat(3, 92px); gap: 8px;
    width: 100%; max-width: 300px; margin-bottom: 10px;
  }
  .btn-extra {
    background: #111; border: 1px solid #2a2a2a; border-radius: 10px;
    color: #bbb; font-size: 0.78rem; padding: 12px 0;
    cursor: pointer; text-align: center; transition: background .15s;
    -webkit-tap-highlight-color: transparent;
  }
  .btn-extra:active { background: #0d2010; border-color: #0c0; color: #0c0; }
  .placeholder { background: transparent; border: none; pointer-events: none; }
</style>
</head>
<body>
<h1>iSMART BOT</h1>
<div class="subtitle">Edge AI Quadruped — iSpark Robotics</div>
<div class="status-bar">Status: <span id="status">IDLE</span></div>
<div class="dpad">
  <div class="placeholder"></div>
  <button class="btn" ontouchstart="cmd('forward')" ontouchend="cmd('stop')" onmousedown="cmd('forward')" onmouseup="cmd('stop')">▲</button>
  <div class="placeholder"></div>
  <button class="btn" ontouchstart="cmd('left')"    ontouchend="cmd('stop')" onmousedown="cmd('left')"    onmouseup="cmd('stop')">◄</button>
  <button class="btn btn-stop" onclick="cmd('stop')">STOP</button>
  <button class="btn" ontouchstart="cmd('right')"   ontouchend="cmd('stop')" onmousedown="cmd('right')"   onmouseup="cmd('stop')">►</button>
  <div class="placeholder"></div>
  <button class="btn" ontouchstart="cmd('backward')" ontouchend="cmd('stop')" onmousedown="cmd('backward')" onmouseup="cmd('stop')">▼</button>
  <div class="placeholder"></div>
</div>
<div class="extras">
  <button class="btn-extra" onclick="cmd('stand')">Stand</button>
  <button class="btn-extra" onclick="cmd('rest')">Rest</button>
  <button class="btn-extra" onclick="cmd('wave')">Wave</button>
  <button class="btn-extra" onclick="cmd('dance')">Dance</button>
  <button class="btn-extra" onclick="cmd('swim')">Swim</button>
  <button class="btn-extra" onclick="cmd('point')">Point</button>
  <button class="btn-extra" onclick="cmd('pushup')">Pushup</button>
  <button class="btn-extra" onclick="cmd('bow')">Bow</button>
  <button class="btn-extra" onclick="cmd('cute')">Cute</button>
  <button class="btn-extra" onclick="cmd('freaky')">Freaky</button>
  <button class="btn-extra" onclick="cmd('worm')">Worm</button>
  <button class="btn-extra" onclick="cmd('shake')">Shake</button>
  <button class="btn-extra" onclick="cmd('shrug')">Shrug</button>
  <button class="btn-extra" onclick="cmd('dead')">Dead</button>
  <button class="btn-extra" onclick="cmd('crab')">Crab</button>
</div>
<script>
let cur = '';
function cmd(c) {
  if (c === cur) return;
  cur = c;
  document.getElementById('status').textContent = c.toUpperCase();
  fetch('/cmd?action=' + c).catch(() => {});
}
document.addEventListener('contextmenu', e => e.preventDefault());
</script>
</body>
</html>
)rawhtml";

void handleRoot() { server.send_P(200, "text/html", WEB_PAGE); }

void handleCmd() {
  if (server.hasArg("action")) {
    currentCmd = server.arg("action");
    // v3.9.3: any new command re-arms the one-shot "rest" transition
    if (currentCmd != "rest") restApplied = false;
  }
  server.send(200, "text/plain", "OK");
}

// ════════════════════════════════════════════════════════════
//  SETUP
// ════════════════════════════════════════════════════════════

void setup() {
  Serial.begin(115200);

  // ── I2C Bus 0 → PCA9685 ──────────────────────────────────
  Wire.begin(PCA_SDA, PCA_SCL);        // D21, D22
  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(50);
  delay(10);
  poseStand();
  Serial.println("PCA9685 ready on Bus 0 (D21/D22)");

  // ── I2C Bus 1 → SSD1306 OLED ─────────────────────────────
  Wire1.begin(OLED_SDA, OLED_SCL);     // D25, D26
  if (!oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("OLED not found — check D25/D26 wiring!");
    // Blink onboard LED to signal error
    pinMode(2, OUTPUT);
    for (int i = 0; i < 6; i++) { digitalWrite(2, HIGH); delay(200); digitalWrite(2, LOW); delay(200); }
  } else {
    Serial.println("OLED ready on Bus 1 (D25/D26)");
  }

  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(18, 26);
  oled.print("iSMART BOT v3.9.5...");
  oled.display();

  // ── WiFi AP ───────────────────────────────────────────────
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  IPAddress ip = WiFi.softAPIP();
  Serial.print("AP IP: "); Serial.println(ip);
  delay(800);
  drawFaceIP(ip.toString());

  // ── HTTP routes ───────────────────────────────────────────
  server.on("/",    handleRoot);
  server.on("/cmd", handleCmd);
  server.begin();

  Serial.println("iSMART BOT v3.9.5 ready!");
}

// ════════════════════════════════════════════════════════════
//  MAIN LOOP
// ════════════════════════════════════════════════════════════

void loop() {
  server.handleClient();
  unsigned long now = millis();

  // ── Movement & poses ─────────────────────────────────────
  // Walking (runWalkPose/etc.), turning, and all pose animations
  // (doWave/etc.) are self-timed blocking sequences that call
  // server.handleClient() throughout via pressingCheck().
  if      (currentCmd == "forward")  { runWalkPose(); }
  else if (currentCmd == "backward") { runWalkBackward(); }
  else if (currentCmd == "left")     { runTurnLeft(); }
  else if (currentCmd == "right")    { runTurnRight(); }
  else if (currentCmd == "wave")     { doWave(); }
  else if (currentCmd == "dance")    { doDance(); }
  else if (currentCmd == "swim")     { doSwim(); }
  else if (currentCmd == "point")    { doPoint(); }
  else if (currentCmd == "pushup")   { doPushup(); }
  else if (currentCmd == "bow")      { doBow(); }
  else if (currentCmd == "cute")     { doCute(); }
  else if (currentCmd == "freaky")   { doFreaky(); }
  else if (currentCmd == "worm")     { doWorm(); }
  else if (currentCmd == "shake")    { doShake(); }
  else if (currentCmd == "shrug")    { doShrug(); }
  else if (currentCmd == "dead")     { doDead(); }
  else if (currentCmd == "crab")     { doCrab(); }
  else if (now - lastStep > GAIT_STEP_MS) {
    // stop/stand/rest still use the gate — these are cheap, repeatable,
    // idle-adjacent transitions rather than one-shot animations.
    lastStep = now;
    // NOTE: like the Sesamo reference, the walk engine itself snaps to
    // stand at burst end (runStandPose). This branch handles a released
    // button mid-stride ("stop") — poseStandSmooth() eases there; swap
    // to poseStand() if you want a Sesamo-style hard snap on stop too.
    if      (currentCmd == "stop")  { poseStandSmooth(); currentCmd = "idle"; }
    else if (currentCmd == "stand") { drawFaceStand(); poseStandSmooth(); pressingCheck(500); currentCmd = "idle"; }
    // "rest" is a persistent state (like "idle") so the sleepy face keeps
    // rendering below until another command arrives. v3.9.3: the pose
    // transition itself runs ONCE (latched) instead of re-interpolating
    // every 280 ms gate tick — that used to block the loop ~90 ms per
    // tick forever while resting, for zero visible movement.
    else if (currentCmd == "rest" && !restApplied) { poseRestSmooth(); restApplied = true; }
  }

  // ── OLED face ─────────────────────────────────────────────
  if (now - lastFaceUpdate > 80) {
    lastFaceUpdate = now;
    if      (currentCmd == "rest") drawFaceRest();
    else if (currentCmd == "idle") updateIdleBlink();
  }
}
