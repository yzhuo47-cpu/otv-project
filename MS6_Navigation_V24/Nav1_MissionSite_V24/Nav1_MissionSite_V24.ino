// MS6 Nav 1 (V24): drive from the landing zone to the mission site and park next to it,
// arm up, right side (arm side) facing the site, where the mission code expects the OTV.
#include "Enes100.h"
#include <Servo.h>

// ===== Settings: check before uploading =====
const int MARKER_ID = 147;    // ArUco ID on our OTV (must appear in the Vision System's "Seen markers")
const int ROOM      = 1201;   // room of the Vision System we connect to
const float MARKER_BACK = 0.055;  // m: marker center is 5.5 cm behind the OTV center (measured) ...
const float MARKER_LEFT = 0.015;  // m: ... and 1.5 cm to its left (measured)

// ===== Mission site (m, from Arena Details) and where we park (measured with the arm over the near-left plot) =====
// The OTV starts on spot A (top) or B (bottom); the site is always on the other spot.
const float MISSION_X        = 0.5;    // x of both spots
const float MISSION_Y_TOP    = 1.5;    // spot A
const float MISSION_Y_BOTTOM = 0.5;    // spot B
const float PARK_SIDE        = 0.26;   // parked: the site center is 26 cm to the OTV's right ...
const float PARK_BACK        = 0.075;  // ... and 7.5 cm behind the OTV center
const float CAM_FIX          = 0.066;  // camera error next to the site (real test): aiming for 26 cm, the wheels touched
                                       // the box (real 19.4 cm = 8.9 half box + 10.5 wheels), so aim 6.6 cm farther
const float TURN_X           = 0.85;   // turn here (x), 35 cm from the site, then drive straight in (was 0.90: arm nearly touched the first box)
const float PARK_MID = 0.15;     // stop this far before the parking spot and face it again (last part)
const float PARK_AIM = 0.14;     // rad (8 deg): driving in along the site, point at most this much off the x direction
const float LOOKAHEAD = 0.3;     // steer toward a point 0.3 m ahead on the line (moving sideways)
const float PARK_TOL = 0.03;              // within 3 cm counts as arrived (driving straight along the mission site)
const float START_X_TOL = 0.15;           // use the start x as the site's x if the camera puts it within 15 cm of x = 0.5

// ===== Arm servos (same pins and angle scale as the mission code; bigger arm angle = lower) =====
const int ARM_PIN = A1;          // upper servo: lifts / lowers the arm
const int BUCKET_PIN = A2;       // lower servo: turns the bucket
const int ARM_MISSION = 58, BUCKET_MISSION = 100;   // arm up, bucket level: driving to the site (ARM_UP, BUCKET_HOLD)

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
bool turnKnown   = false;  // true once turnRate has been measured on a real turn
float driveRate = 0.25;   // m/s at DRIVE_SPEED: starts high (so the first nudge is short), then measured
float stickMs   = 0;      // ms the motors run before the OTV starts to move (friction): learned, added to every burst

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

  // 1. Arm up for the mission. It stays up until we have left the site after the mission.
  moveArm(ARM_MISSION, BUCKET_MISSION);

  // 2. Where to park. Starting on the top spot (y > 1) means the site is the bottom spot, and the other way around.
  //    The arm is on the right: site below -> face +x (0), site above -> face -x (PI).
  //    Both spots are on the same line x = 0.5, and the camera's x error is about the same at both,
  //    so the x the camera gives us at the start is the best x for the site.
  bool siteBelow = (y > 1.0);
  float heading = siteBelow ? 0 : PI;
  float siteX = constrain(x, MISSION_X - START_X_TOL, MISSION_X + START_X_TOL);
  float parkX = siteX + cos(heading) * PARK_BACK;                      // site center ends up behind us ...
  float side = PARK_SIDE + CAM_FIX;                                    // what the camera must read for a real 26 cm
  float parkY = siteBelow ? MISSION_Y_BOTTOM + side : MISSION_Y_TOP - side;   // ... and to our right
  Enes100.println("Nav1: going to mission site");

  // 3. Go to x = TURN_X on the parking line (toward the obstacles, open space, 35 cm from the site) and face
  //    the parking direction there. Turning right next to the site would swing the OTV's corners into it.
  //    Then, if it is more than 6 cm off the parking line, move sideways onto it out here and turn back
  //    (twice at most; the real OTV doesn't turn exactly around its center, so a turn can move it).
  goToPoint(TURN_X, parkY, PARK_TOL);
  turnTo(heading, TURN_TOL);
  for (int i = 0; i < 2 && fabs(parkY - y) > 0.06; i++) {
    moveToY(parkY, x, PARK_TOL);
    turnTo(heading, TURN_TOL);
  }

  // 4. Drive straight in along the site to the parking spot (backward if facing +x, forward if facing -x),
  //    in two parts: first to PARK_MID before the spot, then the rest. Before each part, face the spot,
  //    but never more than 8 deg off the parking direction: coming in at a big angle, the front corner
  //    cuts into the site (real test). Within 6 cm of the line, 8 deg is enough to fix what is left.
  for (int i = 0; i < 2; i++) {
    float aim = atan2(parkY - y, parkX - x) + (siteBelow ? PI : 0);
    turnTo(heading + constrain(angleDiff(aim, heading), -PARK_AIM, PARK_AIM), TURN_TOL / 2);
    slideTo(parkX + (i == 0 ? PARK_MID : 0), parkY);
  }
  float off = siteBelow ? (y - parkY) : (parkY - y);   // > 0: farther from the site than planned, < 0: closer
  Enes100.println("Nav1: parked", off * 100, "cm from the planned distance to the site");
  turnTo(heading, TURN_TOL);
  Enes100.println("Nav1: parked at the mission site");
  Enes100.println("Nav1: motor trim", trim);   // copy into TRIM_START (in every program) so the next run drives straight at once
}

void loop() {
  stopMotors();  // all the work is in setup(); stay still afterwards
}

// Face the point (tx, ty), drive straight to it, and nudge the rest (within tol, at most 4 nudges)
void goToPoint(float tx, float ty, float tol) {
  look();
  turnTo(atan2(ty - y, tx - x), TURN_TOL);
  while (true) {                                            // drive, aiming at the point, until APPROACH away
    if (!readPose()) continue;
    if (sqrt((tx - x) * (tx - x) + (ty - y) * (ty - y)) <= APPROACH) break;
    driveToward(atan2(ty - y, tx - x));
  }
  look();
  for (int i = 0; i < 4; i++) {
    float ahead = (tx - x) * cos(theta) + (ty - y) * sin(theta);   // distance still ahead along the heading
    if (ahead <= tol) break;
    nudge(ahead);
  }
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

// Drive straight to the point (tx, ty) along the current heading, forward or backward, steering so we stay
// on the line (used next to the mission site, where turning would swing the OTV into it). Nudges the rest.
void slideTo(float tx, float ty) {
  look();
  int dir = ((tx - x) * cos(theta) + (ty - y) * sin(theta) >= 0) ? 1 : -1;   // 1 = forward, -1 = backward
  float along = (cos(theta) > 0) ? 0 : PI;                                     // we always slide along x here
  while (true) {
    if (!readPose()) continue;
    if (((tx - x) * cos(theta) + (ty - y) * sin(theta)) * dir <= APPROACH) break;
    float aim = atan2(ty - y, tx - x) + (dir > 0 ? 0 : PI);              // facing this way, we drive at the point,
    aim = along + constrain(angleDiff(aim, along), -PARK_AIM, PARK_AIM);  // but at most 8 deg off the x direction
    float turn = K_HEADING * constrain(angleDiff(aim, theta), -0.3f, 0.3f);   // > 0: turn left
    setMotors(dir * (DRIVE_SPEED - trim) - turn, dir * (DRIVE_SPEED + trim) + turn);
  }
  look();
  for (int i = 0; i < 4; i++) {
    float ahead = (tx - x) * cos(theta) + (ty - y) * sin(theta);   // distance still to go (negative = behind)
    if (fabs(ahead) <= PARK_TOL) break;
    nudge(ahead);
  }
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
