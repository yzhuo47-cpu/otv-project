// MS7 final run (V26): Nav1 -> Mission II and III -> Nav2 -> Nav3 in one program, on the real OTV.
// Navigation = Full_Run_V24 (same code). Mission = the team's mission code, with its own motor functions
// replaced by the navigation ones (same pins).
#include "Enes100.h"
#include <Servo.h>
#include <Arduino_FreeRTOS.h>   // R4: the ENES100 library runs WiFi as a FreeRTOS task

// ===== Settings: check before uploading =====
const int MARKER_ID = 147;    // ArUco ID on our OTV (must appear in the Vision System's "Seen markers")
const int ROOM      = 1201;   // room of the Vision System we connect to
const float MARKER_BACK = 0.055;  // m: marker center is 5.5 cm behind the OTV center (measured) ...
const float MARKER_LEFT = 0.015;  // m: ... and 1.5 cm to its left (measured)

// ===== Ultrasonic sensor (HC-SR04, front center, facing forward) =====
const int TRIG = 12;
const int ECHO = 11;

// ===== OTV size (m): measured on the real OTV (Dec 5), arm folded down =====
const float ARM_REACH  = 0.20;   // OTV center to farthest point of the folded arm (18.5 cm right, 6.5 cm back)
const float HALF_WIDTH = 0.105;  // OTV center to outside of the left wheels
const float ARM_SIDE   = 0.185;  // driving straight, the folded arm sticks out this far to the right (measured)
const float TURN_R     = 0.16;   // OTV center to farthest corner (arm not counted) = room needed to turn in place
const float FRONT      = 0.10;   // OTV center to the front of the ultrasonic sensor

// ===== Mission site (m, from Arena Details) and where we park (measured with the arm over the near-left plot) =====
// The OTV starts on spot A (top) or B (bottom); the site is always on the other spot.
const float MISSION_X        = 0.5;    // x of both spots
const float MISSION_Y_TOP    = 1.5;    // spot A
const float MISSION_Y_BOTTOM = 0.5;    // spot B
const float PARK_SIDE        = 0.26;   // parked: the site center is 26 cm to the OTV's right ...
const float PARK_BACK        = 0.075;  // ... and 7.5 cm behind the OTV center
const float CAM_FIX          = 0.066;  // camera error next to the site (real test): aiming for 26 cm, the wheels touched
                                       // the box (real 19.4 cm = 8.9 half box + 10.5 wheels), so aim 6.6 cm farther
const float PARK_MID = 0.15;     // stop this far before the parking spot and face it again (last part)
const float START_X_TOL = 0.15;           // use the start x as the site's x if the camera puts it within 15 cm of x = 0.5

// ===== Arena (m, from Arena Details) =====
const float OBS_DEPTH = 0.20;             // obstacle size along x (0.2 m x 0.5 m boxes)
const float LANES[3] = {0.5, 1.0, 1.5};   // center y of the 3 obstacle rows (lane 0, 1, 2)
const float COL1_X = 1.5, COL2_X = 2.3;  // center x of the 2 obstacle columns
const float COL_SPLIT = (COL1_X + COL2_X) / 2 - OBS_DEPTH / 2;   // 1.8: between the two front faces (1.4, 2.2)
const float SCAN_X = 0.85;                // where lanes are checked: ~55 cm before column 1 (was 0.90: arm nearly touched the first box)
const float SCAN_ROOM = 0.45;             // keep the OTV center this far from a column 1 box while scanning
const float PAST_OBSTACLES_X = 2.9;       // a hit before this is an obstacle (column 2 ends at 2.4); farther = limbo, log or wall
const float LANE_TOL  = 0.03;             // within 3 cm of a lane line counts as in the lane (driving between obstacles)
const float SCAN_TOL  = 0.06;             // within 6 cm of a lane is enough to scan it, and to start driving in (steering fixes the rest)
const float TURN_X = 0.85;                // after the mission, leave the site straight along x to here first (35 cm from it)
const float PARKED_Y = 0.37;              // |y - 1| below this = parked next to the site (parks about 17 cm from y = 1, start spots 50 cm)
const float PARK_AIM = 0.14;     // rad (8 deg): driving in along the site, point at most this much off the x direction
const float PARK_TOL = 0.03;              // within 3 cm counts as arrived (driving straight along the mission site)
const float NAV2_END_X = 2.8;             // Nav2 ends here: the OTV's rear is about 25 cm past column 2 (ends at 2.4)
const float LOOKAHEAD = 0.3;              // steer toward a point 0.3 m ahead on the line (corrects drift quickly)

// Driving straight, the arm sticks out ARM_SIDE to the right and the wheels HALF_WIDTH to the left: shifting
// left by half the difference leaves the same room on both sides (middle row: 10.5 cm each side)
const float LANE_SHIFT = (ARM_SIDE - HALF_WIDTH) / 2;

const float MIN_SCAN_CM = 25;    // at the scan point a box ahead must be at least this far, or we back up before turning
const float CLEAR_CM = 60;       // gap check: column 2 is ~20 cm ahead if blocked; nothing within 60 cm = lane open
const int REPORT_MS = 500;       // print the ultrasonic reading on the Vision System page at most this often
const int PING_GAP_MS = 60;      // minimum time between two ultrasonic readings (HC-SR04 datasheet)
const float SAFETY_CM = 12;      // backup emergency stop: something this close ahead -> stop and wait (max ~15: column 2 is ~20 cm ahead at the lane change)

// ===== Limbo and goal zone (Nav3; m, from Arena Details) =====
const float LIMBO_Y   = 1.5;    // center of the limbo opening (22 cm side walls leave y = 1.22 to 1.78)
const float DEST_X    = 3.7;    // stop line: middle of the goal zone (3.4-4.0)
const float BLIND_MAX = 0.40;   // farthest we keep driving while the marker is hidden

// Drive left of the opening's center by half of (arm - wheels), 4 cm, so the arm and the left wheels
// each have the same room to the side walls (13.5 cm), plus LIMBO_LEFT more to the left
// (real tests V16, V18: the OTV ended at the right-side wall, the one next to the log)
const float LIMBO_LEFT = 0.06;   // m: too close to the left wall -> lower it; too close to the right wall -> raise it
const float LIMBO_LINE = LIMBO_Y + (ARM_SIDE - HALF_WIDTH) / 2 + LIMBO_LEFT;
const float LINE_OK = 0.06;     // within 6 cm of the limbo line: no sideways move, steering fixes the rest
const float MAX_AIM = 0.14;     // rad (8 deg): steer at most this much toward the limbo line, so it never drives in at a big angle

// ===== Arm servos (bigger arm angle = lower) =====
const int ARM_PIN = A1;          // upper servo: lifts / lowers the arm
const int BUCKET_PIN = A2;       // lower servo: turns the bucket
const int ARM_STOW = 123, BUCKET_STOW = 0;   // arm folded down: obstacles and limbo (OTV 17.6 cm high)

// ===== Mission (from the mission code) =====
// Arm: BIGGER numbers LOWER the arm. Angles tested with the Servo Motion Test (12/4).
// The other arm angles follow from ARM_TOUCH.
const int ARM_TOUCH = 78;             // bucket just touches the orzo
const int ARM_UP = ARM_TOUCH - 20;    // arm up: start position, safe to drive
const int ARM_DOWN = ARM_TOUCH + 45;  // into the substrate
const int ARM_POUR = ARM_TOUCH - 50;  // lifted out of the orzo so the bucket can turn
const int ARM_COVER = ARM_TOUCH - 25; // pour position: lowering the arm here tilts the bucket and pours

// Bucket angles, tested with the Servo Motion Test (12/4)
const int BUCKET_HOLD = 105;  // level: holds the bean, and carries the scooped orzo
const int BUCKET_SCOOP = 0;   // digs the hole, the bean drops in / scoops rocks

const float PLOT_SPACING_CM = 7.3; // how far to back up between two plots (was 7.5: the last pulse moves it a bit past)
const int ROCK_SCOOPS = 3;           // Mission III: how many times to scoop the rocks (1 = once)
const int ARM_MISSION = ARM_UP, BUCKET_MISSION = BUCKET_HOLD;   // Nav1 drives to the site in the mission start position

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
float hitX[3];       // x where the ultrasonic saw something in each lane (99 = nothing)

void setup() {
  // Motor and trigger pins are outputs, echo is an input; motors off until ready
  pinMode(R_EN, OUTPUT); pinMode(R_IN1, OUTPUT); pinMode(R_IN2, OUTPUT);
  pinMode(L_EN, OUTPUT); pinMode(L_IN3, OUTPUT); pinMode(L_IN4, OUTPUT);
  pinMode(TRIG, OUTPUT); pinMode(ECHO, INPUT);
  stopMotors();
  Serial.begin(9600);         // with USB in, mission progress shows in the Serial Monitor
  arm.attach(ARM_PIN);
  bucket.attach(BUCKET_PIN);   // same as the mission code

  // Connect over the R4's built-in Wi-Fi (waits until connected), then wait until the camera sees our marker
  Enes100.begin("The Harvesters", SEED, MARKER_ID, ROOM);
  while (!readPose()) {}
  Enes100.println("MS7 run: start");

  // The navigation parts and the mission, in order. Each starts where the last one stopped.
  nav1();                // to the mission site, arm up, parked next to it
  doMission();           // Mission II (plant the seed) and Mission III (collect rocks)
  if (!nav2()) {         // leave the site, fold the arm, past the 3 obstacles; false = stopped for safety
    Enes100.println("MS7 run: stopped in Nav2");
    return;
  }
  nav3();                // under the limbo into the goal zone

  Enes100.println("MS7 run: done");
  Enes100.println("MS7 run: motor trim", trim);   // copy into TRIM_START so the next run drives straight at once
}

void loop() {
  stopMotors();  // all the work is in setup(); stay still afterwards
}

// ===== Nav1: drive to the mission site and park next to it, arm up, right side facing it =====
void nav1() {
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
}

// ===== Mission II and III (from the mission code) =====
// Start: parked by Nav1, right side facing the site, bucket above the near-left plot (always orzo).
// Mission I is not done in this version: our IR readings were too unstable to tell
// orzo from rocks, and the course doesn't allow sending a guessed answer.
void doMission() {
  say("Mission II: planting the seed in the near-left plot (orzo)");
  missionTwo();

  backUp(PLOT_SPACING_CM);   // move one plot: bucket now above the near-right plot

  say("Mission III: collecting rocks from the near-right plot (rocks)");
  missionThree();

  say("Mission II and III done");
  armNow = arm.read();        // the mission moved the servos itself: tell moveArm where they are now
  bucketNow = bucket.read();
  look();                     // fresh position after backing up, for Nav2
}

// Show a line on the vision system page (and in the Serial Monitor if USB is in).
// One println per line: each print call takes a slot in the library's 8-message queue.
void say(const char *text) {
  Enes100.println(text);
  Serial.println(text);
}

// Mission II: bury the lima bean at least 1 cm deep in the near-left plot.
void missionTwo() {
  moveServo(arm, ARM_DOWN);         // bucket goes into the orzo
  moveServo(bucket, BUCKET_SCOOP);  // scoop out a hole; the bean drops into it
  delay(500);                       // let the bean settle
  moveServo(arm, ARM_POUR);         // lift out of the orzo
  moveServo(bucket, BUCKET_HOLD);   // level: the scooped orzo stays in the bucket
  moveServo(arm, ARM_COVER);        // lower to the pour position: the bucket tilts with the arm and pours
  moveServo(arm, ARM_UP);           // back to the start position
}

// Mission III: collect at least 10 g of rocks from the near-right plot.
// Scoops ROCK_SCOOPS times. Before each extra scoop the bucket opens again above the rock plot
// (rocks still in it may drop back into the plot), then it scoops the same way.
void missionThree() {
  for (int i = 0; i < ROCK_SCOOPS; i++) {
    moveServo(bucket, BUCKET_HOLD);   // open the bucket (already open the first time)
    moveServo(arm, ARM_DOWN);         // bucket goes into the rocks
    moveServo(bucket, BUCKET_SCOOP);  // scoop rocks
    moveServo(arm, ARM_UP);           // lift; bucket stays tilted so the rocks stay in
  }
}

// Back up a set distance (cm), measured with the vision system.
// The vision system only gives position, so the distance is worked out
// from the start position: sqrt(dx^2 + dy^2).
void backUp(float cm) {
  // Wait for a valid start position (-1 = not connected yet, or marker not seen)
  Serial.println("Waiting for position from the vision system...");
  float x0 = -1, y0 = -1;
  while (x0 < 0 || y0 < 0) {
    x0 = Enes100.getX();
    y0 = Enes100.getY();
    delay(50);
  }

  Serial.println("Backing up");
  float backed = 0;
  unsigned long start = millis();
  while (millis() - start < 15000) {        // safety: give up after 15 s
    float mx = Enes100.getX();
    float my = Enes100.getY();
    if (mx >= 0 && my >= 0) {                 // skip readings where the marker isn't seen
      float dx = mx - x0;
      float dy = my - y0;
      backed = sqrt(dx * dx + dy * dy) * 100;   // meters to cm
      if (backed >= cm) break;
    }
    // Short full-power pulse, then stop: slow and easy to stop on target
    setMotors(-255, -255);                  // both sides backward, full power
    delay(80);
    stopMotors();
    delay(350);                             // position updates every 250 ms: wait for a fresh one
  }
  stopMotors();
  Serial.print("Moved ");
  Serial.print(backed, 1);
  Serial.println(" cm");
}

// Move a servo 1 degree every 15 ms (about 67 deg per second),
// so the bucket doesn't throw the bean or the substrate.
void moveServo(Servo &s, int target) {
  int pos = s.read();
  while (pos != target) {
    pos += (target > pos) ? 1 : -1;
    s.write(pos);
    delay(15);
  }
}

// ===== Nav2: leave the site, fold the arm, get past the 3 obstacles. false = stopped for safety =====
bool nav2() {
  Enes100.println("Nav2: start obstacles");

  // 0. Parked next to the mission site (after the mission, arm still out over the site): first leave it
  //    straight along x toward the obstacles, then fold the arm down for the obstacles and the limbo.
  if (x < TURN_X && fabs(y - 1.0) < PARKED_Y && fabs(cos(theta)) > 0.9) {
    Enes100.println("Nav2: leaving the mission site, then folding the arm");
    slideTo(TURN_X, y);
  }
  moveArm(ARM_STOW, BUCKET_STOW);

  readDistanceCM();   // first ultrasonic reading is printed before moving: shows whether the sensor works

  // 1. Scan order: the middle lane first, then the start row (the rumbles are never in the start row, so
  //    it always has a box), and the last lane only if needed. Nav1 parks about 25 cm from y = 1, next to the site,
  //    which is on the other spot from the start: parked below y = 1 -> we started on top (row 2), above -> at
  //    the bottom (row 0). Placed on a start spot instead (y far from 1): that spot is the start.
  bool atPark = fabs(y - 1.0) < PARKED_Y;
  int startRow = atPark ? ((y < 1.0) ? 2 : 0) : ((y > 1.0) ? 2 : 0);
  int order[3] = {1, startRow, 2 - startRow};
  //    Go to the scan point on the middle lane in one straight line (face it, drive, nudge the rest),
  //    so it arrives on the lane and doesn't have to move sideways afterwards.
  goToPoint(SCAN_X, laneY(order[0]), LANE_TOL);

  // 2. Check the lanes before entering the obstacles (plan first, then drive)
  scanLanes(order);

  // 3. Which column blocks each lane? Columns are fixed (x = 1.5 and 2.3), so a hit before COL_SPLIT
  //    is column 1 and a hit before PAST_OBSTACLES_X is column 2 (the limbo, log and wall are farther).
  int col[3];          // 1 or 2 = column of this lane's obstacle, 0 = nothing seen
  int n1 = 0, n2 = 0;  // how many obstacles we saw in column 1 and column 2
  for (int i = 0; i < 3; i++) {
    if (hitX[i] < COL_SPLIT) col[i] = 1;
    else if (hitX[i] < PAST_OBSTACLES_X) col[i] = 2;
    else col[i] = 0;
    if (col[i] == 1) n1++;
    if (col[i] == 2) n2++;
  }
  if (n1 + n2 < 2) {   // the two boxes are always visible, so fewer hits means a sensor problem
    Enes100.println("Nav2: saw fewer than 2 obstacles, check the ultrasonic");
    return false;
  }

  // How far the real columns are from the official x (obstacles placed off, or camera error):
  // every hit is a column's front face, so average the differences. The lane change moves with it.
  float shift = 0;
  for (int i = 0; i < 3; i++) {
    if (col[i] == 1) shift += hitX[i] - (COL1_X - OBS_DEPTH / 2);
    if (col[i] == 2) shift += hitX[i] - (COL2_X - OBS_DEPTH / 2);
  }
  shift = constrain(shift / (n1 + n2), -0.25f, 0.25f);
  Enes100.println("Nav2: columns are", shift * 100, "cm from the official x");

  // 4. Arena rules: one obstacle per row, two in one column and one in the other. The rumbles are low,
  //    so the ultrasonic may miss them: a lane with no hit (or skipped) is the rumbles lane. If both boxes are in the
  //    same column, the rumbles must be in the other one. If not, we don't know where the rumbles are,
  //    so that lane stays 0 and is never used.
  for (int i = 0; i < 3; i++) {
    if (col[i] == 0 && n1 == 2) col[i] = 2;
    if (col[i] == 0 && n2 == 2) col[i] = 1;
  }

  // 5. Every lane is blocked once, so switch lanes once in the gap between the columns:
  //    start in a lane blocked at column 2 (open at column 1), switch to one blocked at column 1
  //    (open at column 2). Pick the pair of lanes closest together.
  int first = -1, second = -1;
  for (int a = 0; a < 3; a++) {
    for (int b = 0; b < 3; b++) {
      if (col[a] != 2 || col[b] != 1) continue;
      if (first < 0 || abs(a - b) < abs(first - second)) { first = a; second = b; }
    }
  }
  if (first < 0) {   // readings don't fit the arena rules: stop instead of guessing
    Enes100.println("Nav2: no path found, check the ultrasonic");
    return false;
  }

  // Where to switch lanes. Moving sideways, the arm points along x (forward when moving up, backward when
  // moving down). Give that side room for the arm (or the wheel corners if bigger), the other side TURN_R.
  // The boxes sit on the crosses on the floor, so a 'shift' of more than 5 cm is mostly camera error at the
  // scan point (the marker is 17 cm high), not a real box position: use at most 5 cm of it here.
  float s = constrain(shift, -0.05f, 0.05f);
  float edge1 = COL1_X + OBS_DEPTH / 2 + s;   // back face of column 1 (1.6 if placed exactly)
  float face2 = COL2_X - OBS_DEPTH / 2 + s;   // front face of column 2 (2.2 if placed exactly)
  float armRoom = max(ARM_REACH, TURN_R);
  float backRoom  = (second > first) ? TURN_R : armRoom;   // room toward column 1 (moving up: arm points forward)
  float frontRoom = (second > first) ? armRoom : TURN_R;   // room toward column 2 (moving down: arm points back)
  float crossX = (edge1 + backRoom + face2 - frontRoom) / 2;   // middle of the gap (by the camera)
  if (face2 - edge1 < armRoom + TURN_R) Enes100.println("Nav2: WARNING gap too small for the arm");
  // If the scan saw a box at column 2 in this lane (the rumbles are low and may not echo), the lane change is
  // placed by the ultrasonic: stop crossCM in front of that box. V21: use the REAL gap the scan measured between
  // that box and the column 1 box of lane "second" (both measured from the same x, so the camera error cancels),
  // not the official columns. Real test: a box placed closer made the OTV move sideways into a column 1 box.
  float crossCM = 0;
  if (hitX[first] < PAST_OBSTACLES_X) {
    float back1 = (hitX[second] < COL_SPLIT) ? hitX[second] + OBS_DEPTH : edge1;   // back face of that column 1 box
    float nearCM = (frontRoom - FRONT) * 100;                             // closest allowed reading (room to turn)
    float farCM  = (hitX[first] - back1 - FRONT - backRoom) * 100;        // farthest (room behind)
    crossCM = max((nearCM + farCM) / 2, SAFETY_CM + 1);                   // middle of that, above the emergency stop
    if (crossCM > farCM - 2) {                                            // no room: stop instead of hitting a box
      Enes100.println("Nav2: not enough room between the boxes to change lanes, stopping");
      return false;
    }
    crossX = hitX[first] - FRONT - crossCM / 100;                         // the same point by the camera
  }

  // 6. Drive lane "first" to the gap, then move sideways to lane "second"
  Enes100.println("Nav2: lane", first, "then", second);
  moveToY(laneY(first), SCAN_X, LANE_TOL);   // within 3 cm of the lane before driving in (steering alone was not enough)
  turnTo(0, TURN_TOL);                       // exact heading before driving in
  driveLaneUntil(first, crossX, crossCM, LANE_TOL);   // stops by the column 2 obstacle ahead if it sees it
  crossX = x;                               // hold the x where we really stopped while moving sideways
  if (!enterLane(second, crossX)) return false;   // something in the way: stop (no crash)

  // 7. Check again in the gap: column 2 is only ~20 cm ahead here, so the ultrasonic sees it clearly.
  //    If this lane is blocked after all, try the third lane, but only if the scan saw it blocked at
  //    column 1 (then column 2 is open; a lane that might hide the rumbles is never tried).
  if (!clearAhead()) {
    int third = 3 - first - second;
    Enes100.println("Nav2: lane", second, "is blocked at column 2");
    if (col[third] != 1) { Enes100.println("Nav2: no safe lane left, stopping"); return false; }
    if (!enterLane(third, crossX)) return false;
    if (!clearAhead()) { Enes100.println("Nav2: lane", third, "is blocked too, stopping"); return false; }
    second = third;
  }

  // 8. Column 2 is open ahead: drive past it without stopping exactly. Later if the columns are farther
  //    than planned (so Nav3 has room to turn), but never past PAST_OBSTACLES_X (room before the limbo).
  Enes100.println("Nav2: lane", second, "is clear, going on");
  driveLaneUntil(second, min(NAV2_END_X + max(shift, 0.0f), PAST_OBSTACLES_X), 0, APPROACH);

  stopMotors();
  Enes100.println("Nav2: past all obstacles");
  return true;
}

// ===== Nav3: under the limbo, into the goal zone =====
void nav3() {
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
}

// Where to drive in row i: in the middle of the free space beside it, then LANE_SHIFT to the left (the arm
// is on the right). The middle row has a row of obstacles on both sides (0.5 m of space). The outer rows have
// the arena wall on one side and no obstacles there (0.75 m of space), so the OTV drives closer to the wall:
// about 22 cm on each side instead of 10. A camera error of a few cm (the marker is 17 cm high, and the
// camera sees it pushed toward the walls) can then never bring the arm close to the middle row's boxes.
float laneY(int i) {
  float low  = (i == 0) ? 0.0 : LANES[i] - 0.25;   // free space below the driving line
  float high = (i == 2) ? 2.0 : LANES[i] + 0.25;   // free space above it
  return (low + high) / 2 + LANE_SHIFT;
}

// Stop in each lane (in this order) at SCAN_X, face +x, and record where the ultrasonic sees something
void scanLanes(int order[3]) {
  float scanX = SCAN_X;                                // moves back if column 1 turns out closer than planned
  for (int k = 0; k < 3; k++) {
    int i = order[k];
    moveToY(LANES[i] + LANE_SHIFT, scanX, SCAN_TOL);   // scan from the row's middle, so the beam can't miss the box
    turnTo(0, TURN_TOL);
    while (!readPose()) {}
    // 9 readings (middle of three medians), so bad readings can't fool the plan
    float d = median3(medianDistanceCM(), medianDistanceCM(), medianDistanceCM());
    hitX[i] = (d > 500) ? 99 : x + FRONT + d / 100.0;   // arena x of the hit = OTV x + sensor offset + distance
    // Print the raw distance too, so a sensor problem is easy to spot
    if (d > 500) Enes100.println("Nav2: lane", i, "no echo");
    else Enes100.println("Nav2: lane", i, "dist", d, "cm, hit at x =", hitX[i]);
    // Box closer than planned (arena or camera off): back up so the next turn can't hit it,
    // and scan the remaining lanes SCAN_ROOM from the box that was really measured (not before x = 0.85)
    if (d < MIN_SCAN_CM) nudge(-(MIN_SCAN_CM - d) / 100);
    if (hitX[i] < COL_SPLIT) scanX = max(min(scanX, hitX[i] - SCAN_ROOM), 0.85f);

    // After 2 lanes: if both had something in them, the 3rd lane holds the last obstacle (one per row), and
    // the arena rules (two in one column, one in the other) say enough to plan. Skip the 3rd lane.
    if (k == 1 && hitX[order[0]] < PAST_OBSTACLES_X && hitX[order[1]] < PAST_OBSTACLES_X) {
      hitX[order[2]] = 99;
      break;
    }
  }
}

// Drive forward along a lane (holding its line) until x reaches xEnd, then nudge to within tol of it.
// tol = APPROACH: no exact stop needed, so just drive to xEnd and stop (no waiting, no nudges).
// stopCM > 0: if the ultrasonic sees the obstacle ahead (near where it should be), stop when it reads stopCM
// instead. That places the OTV by the real obstacle, even if the obstacles are placed off or the camera
// position is off. (A far reading, like the wall behind the rumbles, is ignored. By the camera it still never
// goes more than 10 cm past xEnd.)
void driveLaneUntil(int lane, float xEnd, float stopCM, float tol) {
  // 1. Drive along the lane until about APPROACH before the stop point
  float lastD = 999;
  while (true) {
    if (!readPose()) continue;
    float d = readDistanceCM();
    if (d < SAFETY_CM) { stopMotors(); continue; }                   // emergency stop: wait while something is right ahead
    float left = xEnd - x;                                             // still to go, by the camera
    // By the ultrasonic, but only if two readings in a row agree (one bad reading must not end the drive early).
    // The ultrasonic can only make it stop sooner, never drive farther than the camera says (bad readings).
    if (stopCM > 0 && d < stopCM + left * 100 + 25 && fabs(d - lastD) < 10) left = min((d - stopCM) / 100, left);
    lastD = d;
    if (left <= (tol >= APPROACH ? 0 : APPROACH)) break;
    driveToward(atan2(laneY(lane) - y, LOOKAHEAD));                    // aim at a point ahead on the lane line
  }
  if (tol >= APPROACH) { stopMotors(); return; }
  // 2. Stop, look, and nudge the rest of the way, forward or back (at most 4 nudges).
  //    With a box ahead (stopCM > 0) the ultrasonic gives the real distance to it, while the camera can be
  //    several cm off here. So trust the ultrasonic, both ways, if it is within 25 cm of what the camera
  //    expects (median of 9 readings, so bad readings can't fool it).
  look();
  for (int i = 0; i < 4; i++) {
    float left = xEnd - x;
    if (stopCM > 0) {
      float d = median3(medianDistanceCM(), medianDistanceCM(), medianDistanceCM());
      if (fabs(d - (stopCM + left * 100)) < 25) left = (d - stopCM) / 100;
    }
    if (fabs(left) <= tol) break;
    while (readDistanceCM() < SAFETY_CM) stopMotors();
    nudge(left);
  }
}

// True if nothing is within CLEAR_CM ahead (9 readings, middle of three medians)
bool clearAhead() {
  float d = median3(medianDistanceCM(), medianDistanceCM(), medianDistanceCM());
  return d > CLEAR_CM;
}

// Distance in cm: the middle of 3 readings, so a single bad reading is ignored
float medianDistanceCM() {
  float a = readDistanceCM();
  float b = readDistanceCM();
  float c = readDistanceCM();
  return median3(a, b, c);
}

// Middle value of three numbers
float median3(float a, float b, float c) {
  return max(min(a, b), min(max(a, b), c));
}

// One HC-SR04 reading in cm (999 = no echo, nothing ahead)
float readDistanceCM() {
  // HC-SR04 needs 60 ms between readings (datasheet); faster, it misses the trigger or hears the old echo
  static unsigned long lastPing = 0;
  unsigned long since = millis() - lastPing;
  if (since < PING_GAP_MS) delay(PING_GAP_MS - since);
  lastPing = millis();
  // On the R4 the ENES100 WiFi task (higher priority) can pause our code at any moment and make
  // pulseIn miss the echo. Stop task switching only while timing it (interrupts keep running).
  vTaskSuspendAll();
  digitalWrite(TRIG, LOW);  delayMicroseconds(2);    // 10 us pulse on TRIG starts a measurement
  digitalWrite(TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  long t = pulseIn(ECHO, HIGH, 30000);               // echo time in us (30 ms timeout, about 5 m)
  xTaskResumeAll();                                  // let the WiFi task run again
  float cm = (t == 0) ? 999 : t * 0.0343 / 2;       // sound travels 0.0343 cm/us; divide by 2 for the round trip

  // Feedback on the Vision System page while Nav2 runs: the latest reading, at most every REPORT_MS
  static bool reported = false;          // the first reading is always printed
  static unsigned long lastReport = 0;
  if (!reported || millis() - lastReport >= REPORT_MS) {
    reported = true; lastReport = millis();
    if (t == 0) Enes100.println("Nav2: ultrasonic no echo");
    else Enes100.println("Nav2: ultrasonic", cm, "cm");
  }
  return cm;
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

// Move sideways into a lane in the gap between the columns, then turn back to face +x.
// Real test: after moving down, the OTV was still near the lane edge and turned too far while turning back,
// so the arm swung into the column 2 box. So: arrive first (one more try if still more than 6 cm off), then
// turn back in two steps of about 45 deg, so a turn that runs too long can't swing the arm around to that box.
// V21: first face the way it will move and check with the ultrasonic that nothing is in the way
// (real test: it moved sideways into the end of a box). Something there: don't move, return false.
bool enterLane(int lane, float holdX) {
  float dy = laneY(lane) - y;                        // how far to move (+ = up)
  float side = fabs(dy);
  turnTo((dy > 0) ? PI / 2 : -PI / 2, TURN_TOL);
  float d = median3(medianDistanceCM(), medianDistanceCM(), medianDistanceCM());
  if (d < min(side, 0.5f) * 100 + 10) {             // the way (first 50 cm) plus 10 cm must be free
    Enes100.println("Nav2: something", d, "cm ahead, can't move sideways to lane", lane, ", stopping");
    return false;
  }
  moveToY(laneY(lane), holdX, LANE_TOL);
  if (fabs(y - laneY(lane)) > SCAN_TOL) moveToY(laneY(lane), holdX, LANE_TOL);
  turnTo(theta / 2, LOOSE_TOL);   // halfway back
  turnTo(0, TURN_TOL);
  return true;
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
// Same as moveServo in the mission part, but both servos at once.
void moveArm(int armTarget, int bucketTarget) {
  stopMotors();
  if (armNow < 0) { armNow = armTarget; bucketNow = bucketTarget; }   // first move after power-up: go straight there
  do {
    if (armNow != armTarget)       armNow += (armTarget > armNow) ? 1 : -1;
    if (bucketNow != bucketTarget) bucketNow += (bucketTarget > bucketNow) ? 1 : -1;
    arm.write(armNow);
    bucket.write(bucketNow);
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
