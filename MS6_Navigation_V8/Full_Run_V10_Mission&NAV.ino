// MS7 Full Run (V10): Nav1 -> Mission (I, II, III) -> Nav2 -> Nav3
#include "Enes100.h"
#include <Servo.h>
#include <Arduino_FreeRTOS.h>

// ===== Settings: check before uploading =====
const int MARKER_ID = 147;
const int ROOM      = 1201;
const float MARKER_BACK = 0.06;  // m: marker center behind OTV center

// ===== Ultrasonic sensor (HC-SR04) =====
const int TRIG = 12;
const int ECHO = 11;

// ===== Mission Servos & IR Sensor =====
const int ARM_PIN    = A1;   // upper servo: lifts/lowers arm
const int BUCKET_PIN = A2;   // lower servo: tilts dual-sided bucket
const int IR_PIN     = A0;   // TCRT5000 analog output

// Arm angles (BIGGER = LOWER)
const int ARM_TOUCH  = 78;              // bucket just touches substrate surface
const int ARM_TRAVEL = ARM_TOUCH - 25;  // lifted high & tucked in for Nav1/Nav2/Nav3
const int ARM_UP     = ARM_TOUCH - 15;  // clearance height above site walls
const int ARM_DOWN   = ARM_TOUCH + 8;   // deeper plunge (8 deg) to get >1 cm depth & full rock scoop
const int ARM_POUR   = ARM_TOUCH - 8;   // just above hole for dumping orzo

// Bucket angles
const int BUCKET_HOLD  = 90;   // level: holds bean in top cup
const int BUCKET_SCOOP = 5;    // digs into substrate / drops bean
const int BUCKET_CARRY = 35;   // tilted back so rocks don't bounce out during Nav2/Nav3
const int BUCKET_DUMP  = 135;  // pours collected orzo back over the bean

// IR calibration
const float IR_THRESHOLD   = 21.5;
const bool  ORZO_IS_HIGHER = false;
const float IR_CHECK_ZONE  = 0.5;
const float PLOT_SPACING   = 0.084; // 8.4 cm center-to-center between plots

// ===== OTV Size & Increased Obstacle Offset (m) =====
const float ARM_EXTRA  = 0.135;  // Increased from 0.105 -> adds 3 cm extra clearance on the right
const float ARM_REACH  = 0.14 + ARM_EXTRA;   // 0.275 m right-side reach
const float HALF_WIDTH = 0.115;  // 0.115 m left-side wheel reach
const float TURN_R     = 0.18;   // slightly larger turn radius margin
const float FRONT      = 0.10;   // OTV center to ultrasonic

// ===== Mission Site (m) =====
const float MISSION_X        = 0.50;
const float MISSION_Y_TOP    = 1.50;
const float MISSION_Y_BOTTOM = 0.50;
const float SIDE_DIST        = 0.37;  // Matched to MS3 CAD (37 cm from OTV center to plot center)
const float PARK_TOL         = 0.02;  // 2 cm tolerance at mission site for accurate plot alignment
const float START_X_TOL      = 0.08;

// ===== Obstacles (Nav2; m) =====
const float OBS_DEPTH = 0.20;
const float LANES[3] = {0.5, 1.0, 1.5};
const float COL1_X = 1.5, COL2_X = 2.3;
const float COL_SPLIT = (COL1_X + COL2_X) / 2 - OBS_DEPTH / 2;
const float SCAN_X = 0.88;        // slightly earlier scan to give arm extra turn room
const float SCAN_ROOM = 0.52;     // increased from 0.45 so arm never clips Col 1 while scanning
const float PAST_OBSTACLES_X = 2.9;
const float LANE_TOL  = 0.03;
const float SCAN_TOL  = 0.06;
const float NAV2_END_X = 2.8;
const float LOOKAHEAD = 0.3;

// Shifts lane path left by (0.275 - 0.115)/2 = 0.08 m (8 cm) to center total width in lane
const float LANE_SHIFT = (ARM_REACH - HALF_WIDTH) / 2;

const float MIN_SCAN_CM = 30;     // increased from 25 cm for arm safety
const float CLEAR_CM    = 60;
const int   REPORT_MS   = 500;
const int   PING_GAP_MS = 60;
const float SAFETY_CM   = 14;

// ===== Limbo and Goal Zone (Nav3; m) =====
const float LIMBO_Y    = 1.5;
const float DEST_X     = 3.7;
const float BLIND_MAX  = 0.40;
const float LIMBO_LINE = LIMBO_Y + (ARM_REACH - HALF_WIDTH) / 2;

// ===== L298N Pins =====
const int R_EN = 10, R_IN1 = 9, R_IN2 = 8;
const int L_EN = 5,  L_IN3 = 7, L_IN4 = 6;

// ===== Driving =====
const int   DRIVE_SPEED = 200;
const int   TURN_SPEED  = 170;
const float TURN_TOL    = 0.05;
const float LOOSE_TOL   = 0.15;
const float BIG_ERR     = 0.50;
const float K_HEADING   = 100;
const float K_TRIM      = 50;
const float TRIM_START  = 0;

const int   SETTLE_MS = 500;
const float APPROACH  = 0.15;
float turnRate  = 1.5;
bool  turnKnown = false;
float driveRate = 0.25;

float x, y, theta;
float trim = TRIM_START;
bool  moved = true;
float hitX[3];
bool  siteBelow = false;
float missionY  = 0.5;

Servo arm;
Servo bucket;

void setup() {
  pinMode(R_EN, OUTPUT); pinMode(R_IN1, OUTPUT); pinMode(R_IN2, OUTPUT);
  pinMode(L_EN, OUTPUT); pinMode(L_IN3, OUTPUT); pinMode(L_IN4, OUTPUT);
  pinMode(TRIG, OUTPUT); pinMode(ECHO, INPUT);
  stopMotors();

  // Initialize servos in safe high-travel position before moving
  arm.attach(ARM_PIN);
  bucket.attach(BUCKET_PIN);
  arm.write(ARM_TRAVEL);
  bucket.write(BUCKET_HOLD);

  Enes100.begin("The Harvesters", SEED, MARKER_ID, ROOM);
  while (!readPose()) {}
  Enes100.println("Full run: start");

  nav1();                // 1. Park at mission site
  doMission();           // 2. Plant seed, scoop rocks, classify far plots
  
  // Ensure arm is tucked high before entering obstacles
  moveServo(arm, ARM_TRAVEL);

  if (!nav2()) {         // 3. Navigate obstacles
    Enes100.println("Full run: stopped in Nav2");
    return;
  }
  nav3();                // 4. Under limbo to destination

  Enes100.println("Full run: done");
  Enes100.println("Full run: motor trim", trim);
}

void loop() {
  stopMotors();
}

// ===== Nav1: Drive to the mission site, aligning bucket over Near-Left plot =====
void nav1() {
  siteBelow = (y > 1.0);
  missionY = siteBelow ? MISSION_Y_BOTTOM : MISSION_Y_TOP;
  float parkY = siteBelow ? missionY + SIDE_DIST : missionY - SIDE_DIST;
  Enes100.println("Nav1: going to mission site");

  // Offset X by half plot spacing (-4.2 cm from center along OTV's forward axis) so bucket starts over Near-Left
  float holdX = constrain(x, MISSION_X - START_X_TOL, MISSION_X + START_X_TOL);
  moveToY(parkY, holdX, PARK_TOL);

  // Face +x (0) if site is below, -x (PI) if site is above -> right-side arm points directly at site
  turnTo(siteBelow ? 0 : PI, TURN_TOL);
  
  // Fine-tune X alignment so the bucket is centered on the Near-Left plot (x = MISSION_X - 0.042 if facing +x)
  float nearLeftX = siteBelow ? (MISSION_X - PLOT_SPACING / 2.0) : (MISSION_X + PLOT_SPACING / 2.0);
  nudgeToX(nearLeftX, siteBelow ? 1 : -1);
  
  Enes100.println("Nav1: arrived at mission site");
}

// ===== Mission: Seed Burial (II), Rock Collection (III), and Far Plot Scan (I) =====
void doMission() {
  Enes100.println("Mission: starting tasks");
  moveServo(arm, ARM_UP);

  // --- MISSION II: Bury Seed in Near-Left Plot (Always Orzo) ---
  // Step A: Dig a hole in the orzo and hold the scooped orzo in the bucket
  moveServo(arm, ARM_DOWN);
  moveServo(bucket, BUCKET_SCOOP);  // scoops orzo AND drops the lima bean from the top cup into the hole
  delay(400);
  moveServo(arm, ARM_POUR);         // lift slightly out of substrate with orzo in bucket
  delay(200);
  // Step B: Dump the scooped orzo back on top of the bean to bury it >1 cm deep
  moveServo(bucket, BUCKET_DUMP);
  delay(300);
  // Step C: Lightly tamp/level the orzo over the seed
  moveServo(bucket, BUCKET_HOLD);
  moveServo(arm, ARM_TOUCH);
  delay(200);
  moveServo(arm, ARM_UP);
  Enes100.println("Mission II: seed buried");

  // --- Shift forward 1 plot (8.4 cm) to Near-Right Plot (Always Rocks) ---
  nudge(PLOT_SPACING);
  delay(300);

  // --- MISSION III: Collect >= 10g of Rocks in Near-Right Plot ---
  moveServo(arm, ARM_DOWN);
  // Wiggle bucket while scooping so pebbles settle deeply into the scoop
  for (int i = 0; i < 3; i++) {
    moveServo(bucket, BUCKET_SCOOP);
    delay(150);
    moveServo(bucket, BUCKET_SCOOP + 15);
    delay(150);
  }
  moveServo(bucket, BUCKET_SCOOP);
  delay(200);
  // Tilt back to BUCKET_CARRY before lifting so rocks don't fall out during travel
  moveServo(bucket, BUCKET_CARRY);
  moveServo(arm, ARM_TRAVEL);
  Enes100.println("Mission III: rocks collected");

  // --- MISSION I: Read the Two Far Plots ---
  // Note: If your IR arm reaches the far row from the front, read directly here.
  // Otherwise, this drives around to the back side of the site to scan the far row cleanly:
  float backParkY = siteBelow ? (missionY - SIDE_DIST) : (missionY + SIDE_DIST);
  float detourX   = MISSION_X + 0.42; // swing around the right side of the site
  
  moveToY(y, detourX, 0.04);                 // pull out to the side of the site
  moveToY(backParkY, detourX, 0.04);         // drive to the back Y line
  turnTo(siteBelow ? PI : 0, TURN_TOL);      // turn so right-side IR arm faces the back of the site
  
  // Align with first far plot, scan, shift 1 plot, scan second far plot
  float farFirstX = siteBelow ? (MISSION_X + PLOT_SPACING / 2.0) : (MISSION_X - PLOT_SPACING / 2.0);
  nudgeToX(farFirstX, siteBelow ? -1 : 1);
  
  float ir1 = readPlot();
  nudge(PLOT_SPACING);
  float ir2 = readPlot();

  // From the back, the first plot encountered moving forward is Far-Right, second is Far-Left
  bool farRight = isOrzo(ir1);
  bool farLeft  = isOrzo(ir2);

  int plot;
  if (farLeft && farRight) plot = BOTH;
  else if (farLeft)        plot = ADJACENT;
  else if (farRight)       plot = DIAGONAL;
  else                     plot = NEITHER;

  Enes100.mission(LOCATION, plot);
  Enes100.println("Mission I: pattern sent");
}

// Helper: nudge forward/backward along X to hit an exact plot center
void nudgeToX(float targetX, int facingDir) {
  look();
  for (int i = 0; i < 4; i++) {
    float errX = (targetX - x) * facingDir;
    if (fabs(errX) <= 0.015) break; // within 1.5 cm of plot center
    nudge(errX);
  }
}

// ===== IR & Servo Helpers =====
float readPlot() {
  float total = readIR();
  int scans = 1;
  while (scans < 4 && fabs(total / scans - IR_THRESHOLD) < IR_CHECK_ZONE) {
    total += readIR();
    scans++;
  }
  return total / scans;
}

float readIR() {
  long sum = 0;
  for (int i = 0; i < 50; i++) {
    sum += analogRead(IR_PIN);
    delay(10);
  }
  return sum / 50.0;
}

bool isOrzo(float value) {
  return ORZO_IS_HIGHER ? (value > IR_THRESHOLD) : (value < IR_THRESHOLD);
}

void moveServo(Servo &s, int target) {
  int pos = s.read();
  while (pos != target) {
    pos += (target > pos) ? 1 : -1;
    s.write(pos);
    delay(15);
  }
}

// ===== Nav2: Past the three obstacles =====
bool nav2() {
  Enes100.println("Nav2: start obstacles");
  readDistanceCM();

  bool atPark = fabs(y - 1.0) < 0.3;
  int startRow = atPark ? ((y < 1.0) ? 2 : 0) : ((y > 1.0) ? 2 : 0);
  int order[3] = {1, startRow, 2 - startRow};

  if (fabs(laneY(order[0]) - y) > 0.25) moveToY(laneY(order[0]), x, SCAN_TOL);
  driveTo(SCAN_X - APPROACH, laneY(order[0]), 0.08);
  driveLaneUntil(order[0], SCAN_X, 0, SCAN_TOL);

  scanLanes(order);

  int col[3];
  int n1 = 0, n2 = 0;
  for (int i = 0; i < 3; i++) {
    if (hitX[i] < COL_SPLIT) col[i] = 1;
    else if (hitX[i] < PAST_OBSTACLES_X) col[i] = 2;
    else col[i] = 0;
    if (col[i] == 1) n1++;
    if (col[i] == 2) n2++;
  }
  if (n1 + n2 < 2) {
    Enes100.println("Nav2: saw fewer than 2 obstacles, check the ultrasonic");
    return false;
  }

  float shift = 0;
  for (int i = 0; i < 3; i++) {
    if (col[i] == 1) shift += hitX[i] - (COL1_X - OBS_DEPTH / 2);
    if (col[i] == 2) shift += hitX[i] - (COL2_X - OBS_DEPTH / 2);
  }
  shift = constrain(shift / (n1 + n2), -0.25f, 0.25f);

  for (int i = 0; i < 3; i++) {
    if (col[i] == 0 && n1 == 2) col[i] = 2;
    if (col[i] == 0 && n2 == 2) col[i] = 1;
  }

  int first = -1, second = -1;
  for (int a = 0; a < 3; a++) {
    for (int b = 0; b < 3; b++) {
      if (col[a] != 2 || col[b] != 1) continue;
      if (first < 0 || abs(a - b) < abs(first - second)) { first = a; second = b; }
    }
  }
  if (first < 0) {
    Enes100.println("Nav2: no path found");
    return false;
  }

  float edge1 = COL1_X + OBS_DEPTH / 2 + shift;
  float face2 = COL2_X - OBS_DEPTH / 2 + shift;
  float armRoom = max(ARM_REACH, TURN_R);
  float crossX;
  if (second > first) crossX = (edge1 + TURN_R + face2 - armRoom) / 2;
  else                crossX = (edge1 + armRoom + face2 - TURN_R) / 2;
  float crossCM = (face2 - crossX - FRONT) * 100;

  Enes100.println("Nav2: lane", first, "then", second);
  moveToY(laneY(first), SCAN_X, LANE_TOL);
  turnTo(0, TURN_TOL);
  driveLaneUntil(first, crossX, crossCM, LANE_TOL);
  crossX = x;
  moveToY(laneY(second), crossX, LANE_TOL);
  turnTo(0, TURN_TOL);

  if (!clearAhead()) {
    int third = 3 - first - second;
    if (col[third] != 1) return false;
    moveToY(laneY(third), crossX, LANE_TOL);
    turnTo(0, TURN_TOL);
    if (!clearAhead()) return false;
    second = third;
  }

  driveLaneUntil(second, min(NAV2_END_X + max(shift, 0.0f), PAST_OBSTACLES_X), 0, APPROACH);
  stopMotors();
  Enes100.println("Nav2: past all obstacles");
  return true;
}

// ===== Nav3: Under the limbo and into the goal zone =====
void nav3() {
  Enes100.println("Nav3: going to destination");
  trim = TRIM_START;

  bool onLine = fabs(LIMBO_LINE - y) <= 0.05 && fabs(angleDiff(0, theta)) <= LOOSE_TOL;
  if (!onLine) {
    moveToY(LIMBO_LINE, x, LANE_TOL);
    turnTo(0, TURN_TOL);
  }

  float startX = x, lastX = x;
  unsigned long startT = millis(), lastT = startT;
  while (true) {
    if (Enes100.isVisible()) {
      readCenter();
      lastX = x;
      lastT = millis();
      if (x >= DEST_X) break;
      driveToward(atan2(LIMBO_LINE - y, LOOKAHEAD));
    } else {
      float driveTime = (lastT - startT) / 1000.0;
      float speed = (driveTime > 1.0) ? (lastX - startX) / driveTime : 0;
      float guessX = lastX + speed * (millis() - lastT) / 1000.0;
      if (speed <= 0 || guessX - lastX > BLIND_MAX) {
        stopMotors();
        delay(50);
      } else if (guessX >= DEST_X) {
        break;
      } else {
        setMotors(DRIVE_SPEED - (int)trim, DRIVE_SPEED + (int)trim);
      }
    }
  }
  stopMotors();
  Enes100.println("Nav3: in destination zone");
}

// ===== Navigation & Motor Primitives =====
float laneY(int i) {
  return LANES[i] + LANE_SHIFT;
}

void scanLanes(int order[3]) {
  float scanX = SCAN_X;
  for (int k = 0; k < 3; k++) {
    int i = order[k];
    moveToY(laneY(i), scanX, SCAN_TOL);
    turnTo(0, TURN_TOL);
    while (!readPose()) {}
    float d = median3(medianDistanceCM(), medianDistanceCM(), medianDistanceCM());
    hitX[i] = (d > 500) ? 99 : x + FRONT + d / 100.0;
    if (d < MIN_SCAN_CM) nudge(-(MIN_SCAN_CM - d) / 100);
    if (hitX[i] < COL_SPLIT) scanX = max(min(scanX, hitX[i] - SCAN_ROOM), 0.80f);
    if (k == 1 && hitX[order[0]] < PAST_OBSTACLES_X && hitX[order[1]] < PAST_OBSTACLES_X) {
      hitX[order[2]] = 99;
      break;
    }
  }
}

void driveLaneUntil(int lane, float xEnd, float stopCM, float tol) {
  float lastD = 999;
  while (true) {
    if (!readPose()) continue;
    float d = readDistanceCM();
    if (d < SAFETY_CM) { stopMotors(); continue; }
    float left = xEnd - x;
    if (stopCM > 0 && d < stopCM + left * 100 + 25 && fabs(d - lastD) < 10) left = min((d - stopCM) / 100, left + 0.10f);
    lastD = d;
    if (left <= (tol >= APPROACH ? 0 : APPROACH)) break;
    driveToward(atan2(laneY(lane) - y, LOOKAHEAD));
  }
  if (tol >= APPROACH) { stopMotors(); return; }
  look();
  while (true) {
    float left = xEnd - x;
    if (stopCM > 0) {
      float d = medianDistanceCM();
      if (d < stopCM + left * 100 + 25) left = min((d - stopCM) / 100, left + 0.10f);
    }
    if (left <= tol) break;
    while (readDistanceCM() < SAFETY_CM) stopMotors();
    nudge(left);
  }
}

bool clearAhead() {
  return median3(medianDistanceCM(), medianDistanceCM(), medianDistanceCM()) > CLEAR_CM;
}

float medianDistanceCM() {
  return median3(readDistanceCM(), readDistanceCM(), readDistanceCM());
}

float median3(float a, float b, float c) {
  return max(min(a, b), min(max(a, b), c));
}

float readDistanceCM() {
  static unsigned long lastPing = 0;
  unsigned long since = millis() - lastPing;
  if (since < PING_GAP_MS) delay(PING_GAP_MS - since);
  lastPing = millis();
  vTaskSuspendAll();
  digitalWrite(TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  long t = pulseIn(ECHO, HIGH, 30000);
  xTaskResumeAll();
  return (t == 0) ? 999 : t * 0.0343 / 2;
}

void driveTo(float tx, float ty, float tol) {
  while (true) {
    if (!readPose()) continue;
    float dx = tx - x, dy = ty - y;
    if (sqrt(dx * dx + dy * dy) <= tol || x >= tx) break;
    driveToward(atan2(dy, dx));
  }
}

void moveToY(float targetY, float holdX, float tol) {
  look();
  if (fabs(targetY - y) < tol) return;
  float dir = (targetY > y) ? 1 : -1;
  float heading = dir * PI / 2;
  turnTo(heading, (tol < 0.05) ? TURN_TOL : LOOSE_TOL);
  while (true) {
    if (!readPose()) continue;
    if ((targetY - y) * dir <= APPROACH) break;
    driveToward(atan2(dir * LOOKAHEAD, holdX - x));
  }
  look();
  while ((targetY - y) * dir > tol) nudge((targetY - y) * dir);
}

void driveToward(float targetAngle) {
  float err = angleDiff(targetAngle, theta);
  if (fabs(err) > BIG_ERR) {
    turnTo(targetAngle, LOOSE_TOL);
    return;
  }
  static unsigned long lastMs = 0;
  unsigned long now = millis();
  if (now - lastMs < 200) trim = constrain(trim + K_TRIM * err * (now - lastMs) / 1000.0f, -40.0f, 40.0f);
  lastMs = now;
  int corr = K_HEADING * err + trim;
  setMotors(DRIVE_SPEED - corr, DRIVE_SPEED + corr);
}

void turnTo(float targetAngle, float tol) {
  look();
  for (int burst = 0; burst < 12; burst++) {
    float err = angleDiff(targetAngle, theta);
    if (fabs(err) < tol) break;
    float ms = fabs(err) / turnRate * (turnKnown ? 950 : 800);
    ms = constrain(ms, 30.0f, turnKnown ? 3000.0f : 1500.0f);
    float before = theta;
    if (err > 0) setMotors(-TURN_SPEED, TURN_SPEED);
    else         setMotors(TURN_SPEED, -TURN_SPEED);
    delay((unsigned long)ms);
    look();
    float turned = fabs(angleDiff(theta, before));
    if (!turnKnown || turned > 0.2) turnRate = constrain((turnRate + turned / (ms / 1000)) / 2, 0.2f, 4.0f);
    if (turned > 0.3) turnKnown = true;
  }
}

void look() {
  stopMotors();
  if (moved) delay(SETTLE_MS);
  moved = false;
  while (!readPose()) {}
}

void nudge(float dist) {
  float ms = fabs(dist) / driveRate * 1000;
  ms = constrain(ms, 80.0f, 1500.0f);
  float x0 = x, y0 = y;
  int dir = (dist >= 0) ? 1 : -1;
  setMotors(dir * (DRIVE_SPEED - (int)trim), dir * (DRIVE_SPEED + (int)trim));
  delay((unsigned long)ms);
  look();
  float measured = sqrt((x - x0) * (x - x0) + (y - y0) * (y - y0)) / (ms / 1000);
  driveRate = constrain((driveRate + measured) / 2, 0.03f, 0.5f);
}

bool readPose() {
  if (!Enes100.isVisible()) {
    stopMotors();
    delay(50);
    return false;
  }
  readCenter();
  return true;
}

void readCenter() {
  theta = Enes100.getTheta();
  x = Enes100.getX() + MARKER_BACK * cos(theta);
  y = Enes100.getY() + MARKER_BACK * sin(theta);
}

float angleDiff(float target, float current) {
  float d = target - current;
  while (d > PI)  d -= 2 * PI;
  while (d < -PI) d += 2 * PI;
  return d;
}

void setMotors(int left, int right) {
  if (left != 0 || right != 0) moved = true;
  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);
  digitalWrite(L_IN3, left >= 0 ? HIGH : LOW);
  digitalWrite(L_IN4, left >= 0 ? LOW : HIGH);
  analogWrite(L_EN, abs(left));
  digitalWrite(R_IN1, right >= 0 ? HIGH : LOW);
  digitalWrite(R_IN2, right >= 0 ? LOW : HIGH);
  analogWrite(R_EN, abs(right));
}

void stopMotors() {
  analogWrite(L_EN, 0);
  analogWrite(R_EN, 0);
}
