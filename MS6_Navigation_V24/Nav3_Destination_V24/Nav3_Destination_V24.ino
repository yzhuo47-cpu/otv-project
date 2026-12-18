// MS6 Nav 3 (V24): drive under the limbo and completely into the goal zone.
// Start after the obstacles (where Nav2 ends, x = 2.9).
#include "Enes100.h"
#include <Servo.h>

// ===== Settings: check before uploading =====
const int MARKER_ID = 147;    // ArUco ID on our OTV (must appear in the Vision System's "Seen markers")
const int ROOM      = 1201;   // room of the Vision System we connect to
const float MARKER_BACK = 0.055;  // m: marker center is 5.5 cm behind the OTV center (measured) ...
const float MARKER_LEFT = 0.015;  // m: ... and 1.5 cm to its left (measured)

// ===== OTV size (m): measured on the real OTV (Dec 5), arm folded down =====
const float HALF_WIDTH = 0.105;  // OTV center to outside of the left wheels
const float ARM_SIDE   = 0.185;  // driving straight, the folded arm sticks out this far to the right (measured)

// ===== Arena (m, from Arena Details) =====
const float LIMBO_Y   = 1.5;    // center of the limbo opening (22 cm side walls leave y = 1.22 to 1.78)
const float DEST_X    = 3.7;    // stop line: middle of the goal zone (3.4-4.0)
const float LOOKAHEAD = 0.3;    // steer toward a point 0.3 m ahead on the line (corrects drift quickly)
const float BLIND_MAX = 0.40;   // farthest we keep driving while the marker is hidden
const float LANE_TOL  = 0.03;   // within 3 cm of the limbo line counts as lined up

// Drive left of the opening's center by half of (arm - wheels), 4 cm, so the arm and the left wheels
// each have the same room to the side walls (13.5 cm), plus LIMBO_LEFT more to the left
// (real tests V16, V18: the OTV ended at the right-side wall, the one next to the log)
const float LIMBO_LEFT = 0.06;   // m: too close to the left wall -> lower it; too close to the right wall -> raise it
const float LIMBO_LINE = LIMBO_Y + (ARM_SIDE - HALF_WIDTH) / 2 + LIMBO_LEFT;
const float LINE_OK = 0.06;     // within 6 cm of the limbo line: no sideways move, steering fixes the rest
const float MAX_AIM = 0.14;     // rad (8 deg): steer at most this much toward the limbo line, so it never drives in at a big angle

// ===== Arm servos (same pins and angle scale as the mission code; bigger arm angle = lower) =====
const int ARM_PIN = A1;          // upper servo: lifts / lowers the arm
const int BUCKET_PIN = A2;       // lower servo: turns the bucket
const int ARM_STOW = 123, BUCKET_STOW = 0;          // arm folded down: obstacles and limbo (OTV 17.6 cm high)

// ===== L298N pins (same wiring as MS5) =====
const int R_EN = 10, R_IN1 = 9, R_IN2 = 8;   // right motors: speed (PWM), direction, direction
const int L_EN = 5,  L_IN3 = 7, L_IN4 = 6;   // left motors: speed (PWM), direction, direction

// ===== Driving =====
const int   DRIVE_SPEED = 200;   // PWM 0-255 when driving forward
const int   TURN_SPEED  = 170;   // PWM 0-255 when turning in place
const float TURN_TOL    = 0.07;  // rad (~4 deg): precise turn (before ultrasonic checks, arm facing the site)
const float LOOSE_TOL   = 0.15;  // rad (~9 deg): enough before driving, because steering fixes the rest
const float BIG_ERR     = 0.50;  // rad (~30 deg): bigger heading error -> stop and turn in place first
const float K_HEADING   = 100;   // steering strength: PWM change per rad of heading error
const float K_TRIM      = 50;    // how fast the left/right motor difference is learned (PWM per rad per s)
const float TRIM_START  = 0;     // starting motor difference: copy the "motor trim" a run prints at the end

// ===== Camera timing: the R4 library gets a new position only every 250 ms (plus network delay) =====
const int   SETTLE_MS = 500;    // after stopping, wait this long so the position shows where we stopped
const float APPROACH  = 0.15;   // m: drive normally until this close to a stop point, then finish with nudges
float turnRate  = 1.5;    // rad/s at TURN_SPEED: starts high (so the first burst is short), then measured
float driveRate = 0.25;   // m/s at DRIVE_SPEED: starts high (so the first nudge is short), then measured
float stickMs   = 0;      // ms the motors run before the OTV starts to move (friction): learned, added to every burst
bool turnKnown   = false;  // true once turnRate has been measured on a real turn

float x, y, theta;   // latest OTV center position (m) and heading (rad)
float trim = TRIM_START;   // learned left/right motor difference (PWM), so the OTV drives straight
bool moved = true;   // has the OTV moved since the last look()? (if not, its position is already fresh)
Servo arm, bucket;
int armNow = -1, bucketNow = -1;   // angles last sent to the servos (-1 = none yet)

void setup() {
  // Motor pins are outputs; keep the motors off until we are ready
  pinMode(R_EN, OUTPUT); pinMode(R_IN1, OUTPUT); pinMode(R_IN2, OUTPUT);
  pinMode(L_EN, OUTPUT); pinMode(L_IN3, OUTPUT); pinMode(L_IN4, OUTPUT);
  stopMotors();
  arm.attach(ARM_PIN);
  bucket.attach(BUCKET_PIN, 300, 2600);   // same as the mission code

  // Connect over the R4's built-in Wi-Fi (waits until connected), then wait until the camera sees our marker
  Enes100.begin("The Harvesters", SEED, MARKER_ID, ROOM);
  while (!readPose()) {}
  Enes100.println("Nav3: going to destination");
  moveArm(ARM_STOW, BUCKET_STOW);   // arm folded down, so the OTV fits under the limbo (17.6 cm)

  // Under the limbo the marker is hidden and the OTV drives blind, kept straight only by trim.
  // Start Nav3 from TRIM_START, not from what Nav1/Nav2 learned, so the full run drives the limbo
  // exactly like the separate Nav3 program (which got through the limbo on the real OTV).
  trim = TRIM_START;

  // 1. Get onto the limbo line facing +x. Already within 6 cm (coming from the top row): no sideways move,
  //    the steering below fixes that (fewer turns in front of the limbo). Otherwise move sideways onto the
  //    line, then turn to +x; the real OTV doesn't turn exactly around its center, so if that turn left it
  //    more than 6 cm off again, do it once more.
  for (int i = 0; i < 2 && fabs(LIMBO_LINE - y) > LINE_OK; i++) {
    moveToY(LIMBO_LINE, x, LANE_TOL);
    turnTo(0, TURN_TOL);
  }
  turnTo(0, TURN_TOL);   // face +x exactly before driving in

  // 2. Drive straight under the limbo to DEST_X.
  //    The limbo rod can hide the marker from the camera. Instead of stopping, keep driving straight
  //    and estimate x from the speed measured so far on this run.
  float startX = x, lastX = x;
  unsigned long startT = millis(), lastT = startT;
  while (true) {
    if (Enes100.isVisible()) {
      // Marker visible: normal driving, and remember this as the last good position
      readCenter();
      lastX = x;
      lastT = millis();
      if (x >= DEST_X) break;
      float aim = atan2(LIMBO_LINE - y, LOOKAHEAD);      // toward a point ahead on the limbo line ...
      driveToward(constrain(aim, -MAX_AIM, MAX_AIM));     // ... but at most 8 deg, never in at a big angle
    } else {
      // Marker hidden: estimate x = last x + speed * time since we last saw it
      float driveTime = (lastT - startT) / 1000.0;                          // s driven while visible
      float speed = (driveTime > 1.0) ? (lastX - startX) / driveTime : 0;   // m/s (needs 1 s of data)
      float guessX = lastX + speed * (millis() - lastT) / 1000.0;
      if (speed <= 0 || guessX - lastX > BLIND_MAX) {   // no speed yet, or hidden too long: stop and wait
        stopMotors();
        delay(50);
      } else if (guessX >= DEST_X) {
        break;                                           // estimate says we reached the stop line
      } else {
        setMotors(DRIVE_SPEED - (int)trim, DRIVE_SPEED + (int)trim);   // keep going straight (with the learned motor difference)
      }
    }
  }
  stopMotors();
  Enes100.println("Nav3: in destination zone");
  Enes100.println("Nav3: motor trim", trim);   // copy into TRIM_START (in every program) so the next run drives straight at once
}

void loop() {
  stopMotors();  // all the work is in setup(); stay still afterwards
}

// Move straight up or down to within tol of targetY, steering to stay at x = holdX
void moveToY(float targetY, float holdX, float tol) {
  look();
  if (fabs(targetY - y) < tol) return;        // already there
  float dir = (targetY > y) ? 1 : -1;         // +1 = up (+y), -1 = down
  float heading = dir * PI / 2;               // face +PI/2 (up) or -PI/2 (down)
  turnTo(heading, (tol < 0.05) ? TURN_TOL : LOOSE_TOL);   // an exact move (3 cm) also turns exactly first
  // 1. Drive until APPROACH before targetY (aim slightly back toward holdX if we drift in x)
  while (true) {
    if (!readPose()) continue;
    if ((targetY - y) * dir <= APPROACH) break;
    driveToward(atan2(dir * LOOKAHEAD, holdX - x));
  }
  // 2. Stop, look, and nudge the rest of the way (or stop if we already passed it), at most 4 nudges
  look();
  for (int i = 0; i < 4 && (targetY - y) * dir > tol; i++) nudge((targetY - y) * dir);
}

// Drive forward while steering toward targetAngle (rad)
void driveToward(float targetAngle) {
  float err = angleDiff(targetAngle, theta);   // > 0: target is to the left, < 0: to the right
  if (fabs(err) > BIG_ERR) {                   // too far off to steer smoothly: turn in place first
    turnTo(targetAngle, LOOSE_TOL);
    return;
  }
  // If one motor is weaker, the OTV keeps pulling to one side and we keep steering the same way.
  // Slowly add that steady correction to trim, so it drives straight instead of sitting off the line.
  static unsigned long lastMs = 0;
  unsigned long now = millis();
  if (now - lastMs < 200) trim = constrain(trim + K_TRIM * err * (now - lastMs) / 1000.0f, -40.0f, 40.0f);
  lastMs = now;
  int corr = K_HEADING * err + trim;           // steering grows with the error, plus the learned motor difference
  setMotors(DRIVE_SPEED - corr, DRIVE_SPEED + corr);   // one side slower, the other faster: curve toward the target
}

// Turn in place until the heading is within tol of targetAngle
void turnTo(float targetAngle, float tol) {
  // Turn in bursts: turn for the time most of the error should take, stop, look, repeat.
  // (Turning until the camera says "done" overshoots, because the position is up to ~0.5 s old.)
  // While the turning speed is a guess: 80% of the error, bursts up to 1.5 s.
  // Once it has been measured: 95% and up to 3 s, so most turns take one burst.
  // Close to the target, at most 2 small fixes: then it is close enough (stops it adjusting again and again).
  look();
  int fixes = 0;
  for (int burst = 0; burst < 12; burst++) {   // at most 12 bursts, so it can never swing back and forth forever
    float err = angleDiff(targetAngle, theta);
    if (fabs(err) < tol) break;
    if (fabs(err) < 2 * tol && ++fixes > 2) break;
    float ms = fabs(err) / turnRate * (turnKnown ? 950 : 800);   // turning time (ms)
    ms = constrain(ms, 30.0f, turnKnown ? 3000.0f : 1500.0f) + stickMs;   // + the time before it starts to move
    float before = theta;
    if (err > 0) setMotors(-TURN_SPEED, TURN_SPEED);   // left side back, right side forward: turn left (CCW)
    else         setMotors(TURN_SPEED, -TURN_SPEED);   // left side forward, right side back: turn right (CW)
    delay((unsigned long)ms);
    look();
    // Learn: didn't move at all -> start every burst longer; moved -> how fast this OTV really turns.
    // Once known, tiny bursts are not used to learn the speed (the wheels barely get going in them).
    float turned = fabs(angleDiff(theta, before));
    if (turned < 0.02) stickMs = min(stickMs + 30, 300.0f);
    else if (!turnKnown || turned > 0.2) turnRate = constrain((turnRate + turned / ((ms - stickMs) / 1000)) / 2, 0.2f, 4.0f);
    if (turned > 0.3) turnKnown = true;         // a real turn was measured: trust turnRate from now on
  }
}

// Stop, then wait until the camera position shows where we stopped (it updates only every ~250 ms).
// If the OTV hasn't moved since the last look, the position is already fresh: no need to wait again.
void look() {
  stopMotors();
  if (moved) delay(SETTLE_MS);
  moved = false;
  while (!readPose()) {}
}

// Move the arm and bucket servos to these angles, 1 degree every 15 ms so nothing swings hard.
// Same angle scale as the mission code (0 = 544 us, 180 = 2400 us).
void moveArm(int armTarget, int bucketTarget) {
  stopMotors();
  if (armNow < 0) { armNow = armTarget; bucketNow = bucketTarget; }   // first move after power-up: go straight there
  do {
    if (armNow != armTarget)       armNow += (armTarget > armNow) ? 1 : -1;
    if (bucketNow != bucketTarget) bucketNow += (bucketTarget > bucketNow) ? 1 : -1;
    arm.writeMicroseconds(544 + (long)armNow * 1856 / 180);
    bucket.writeMicroseconds(544 + (long)bucketNow * 1856 / 180);
    delay(15);
  } while (armNow != armTarget || bucketNow != bucketTarget);
  delay(300);   // let the arm settle
}

// Drive straight about dist m in one short burst (negative = backward), then stop and look
void nudge(float dist) {
  float ms = fabs(dist) / driveRate * 1000;     // driving time (ms)
  ms = constrain(ms, 80.0f, 1500.0f) + stickMs;  // + the time before it starts to move
  float x0 = x, y0 = y;
  int dir = (dist >= 0) ? 1 : -1;
  setMotors(dir * (DRIVE_SPEED - (int)trim), dir * (DRIVE_SPEED + (int)trim));   // straight, with the learned motor difference
  delay((unsigned long)ms);
  look();
  // Learn: didn't move at all -> start every burst longer; moved -> how fast this OTV really drives
  float moved = sqrt((x - x0) * (x - x0) + (y - y0) * (y - y0));
  if (moved < 0.005) stickMs = min(stickMs + 30, 300.0f);
  else driveRate = constrain((driveRate + moved / ((ms - stickMs) / 1000)) / 2, 0.03f, 0.5f);
}

// Read x, y, theta from the Vision System.
// If the marker is not visible the values are not valid (the page shows -1), so stop and return false.
bool readPose() {
  if (!Enes100.isVisible()) {
    stopMotors();
    delay(50);
    return false;
  }
  readCenter();
  return true;
}

// The Vision System gives the marker's position. The OTV center is MARKER_BACK in front of it
// and MARKER_LEFT to its right, so move it there.
void readCenter() {
  theta = Enes100.getTheta();
  x = Enes100.getX() + MARKER_BACK * cos(theta) + MARKER_LEFT * sin(theta);
  y = Enes100.getY() + MARKER_BACK * sin(theta) - MARKER_LEFT * cos(theta);
}

// target - current, wrapped to -PI..PI so the OTV always turns the short way
// (example: from 3.0 to -3.0 rad gives +0.28, not -6.0)
float angleDiff(float target, float current) {
  float d = target - current;
  while (d > PI)  d -= 2 * PI;
  while (d < -PI) d += 2 * PI;
  return d;
}

// Set each side's speed from -255 to 255 (negative = backward).
// Direction pins: IN1/IN3 HIGH + IN2/IN4 LOW = forward. Speed: PWM on ENA/ENB.
void setMotors(int left, int right) {
  if (left != 0 || right != 0) moved = true;   // the next look() has to wait for a fresh position
  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);

  digitalWrite(L_IN3, left >= 0 ? HIGH : LOW);    // left direction
  digitalWrite(L_IN4, left >= 0 ? LOW : HIGH);
  analogWrite(L_EN, abs(left));                   // left speed

  digitalWrite(R_IN1, right >= 0 ? HIGH : LOW);   // right direction
  digitalWrite(R_IN2, right >= 0 ? LOW : HIGH);
  analogWrite(R_EN, abs(right));                  // right speed
}

// Stop both sides (speed 0)
void stopMotors() {
  analogWrite(L_EN, 0);
  analogWrite(R_EN, 0);
}
