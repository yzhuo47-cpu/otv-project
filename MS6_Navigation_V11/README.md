# MS6 Navigation V11 – The Harvesters

Code for the three MS6 navigation objectives, on the real OTV (school **Arduino UNO R4 WiFi**).
Each objective is its own program, so you can demo them separately. `Full_Run_V11` runs all of them in one go.
V11 is V10 with the OTV measured on Dec 5, the arm controlled by the code (up to the mission site, folded for the obstacles and the limbo), and Nav1 parking exactly where the mission code needs the OTV. V10 is V9 (whose full run worked on the real OTV) without the constant small adjusting. V9 is V8 with a little more room for the arm (15 cm instead of 14 cm) and our marker ID (147) already set. V8 is V7 with Nav3 done the same way as the separate Nav3 program, which got through the limbo on the real OTV (the V5 full run did not). V7 was V6 with the obstacle part as exact as V5 again, and V6 was V5 (which works on the real OTV) with fewer stops. Keep V5 as the backup.

| Program | Objective | Start the OTV | It stops when |
|---|---|---|---|
| `Nav1_MissionSite_V11` | Within 150 mm of the mission site | Spot A or B in the landing zone | Parked next to the site, arm up: the site center is 26 cm to its right and 7.5 cm behind its center |
| `Nav2_Obstacles_V11` | Completely past the 3 obstacles (2 boxes + rumbles, all avoided) | Where Nav1 stopped (or on spot A or B) | x ≈ 2.8 m |
| `Nav3_Destination_V11` | Completely into the goal zone | After the obstacles (where Nav2 stopped) | x = 3.7 m |
| `Full_Run_V11` | The whole course: Nav1 → mission (paste the mission code into `doMission()`) → Nav2 → Nav3 | Spot A or B in the landing zone | x = 3.7 m (goal zone), or earlier if Nav2 stops for safety |

The OTV does **not** need to go back to the start between programs. Each one starts where the last one stopped.

**New in V11** (V10 + real OTV sizes, arm control, parking for the mission):
- **Measured sizes** (Dec 5): ultrasonic 10 cm in front of the center, left wheels 10.5 cm (was 11.5), farthest corner 16 cm (was 17), marker 5.5 cm behind and **1.5 cm left** of the center (was 6 cm behind, centered: positions were 1.5 cm off before). The folded arm reaches 18.5 cm right and 6.5 cm back (about 20 cm, `ARM_REACH`); the OTV is 17.6 cm high with it folded.
- **The code moves the arm** (servos on A1, A2, same angles and scale as the mission code). Nav1 raises it to the mission start position (`ARM_MISSION` 58, `BUCKET_MISSION` 100). After the mission, Nav2 first drives away from the site, then folds it (`ARM_STOW` 123, `BUCKET_STOW` 0). Nav3 makes sure it is folded (needed to fit under the 18.4 cm limbo).
- **Nav1 parks where the mission code needs the OTV:** the site center 26 cm to its right and 7.5 cm behind its center (measured). Turning that close to the site would swing the OTV's corners into it, so Nav1 turns 35 cm away (on the obstacle side, open space), facing the parking spot, then drives straight in along the site (backward if the site is below, forward if it is above), steering so it stays on the line. In the simulation it parks within 3 cm sideways and 4.5 cm along the site, without touching it.
- **Nav2 leaves the site the same way:** straight along it toward the obstacles to x = 0.85, then folds the arm, then turns toward the middle lane.
- The mission site can be placed up to 5 cm from its official spot (Arena Details), and Nav1 parks relative to the official spot. So the real gap can be a few cm off from what you measured.

**New in V10** (V9 + much less adjusting):
- **Straight to the middle lane.** V9 drove diagonally from Nav1's parking spot toward the middle lane, often stopped short of it (to the right), and then had to move sideways onto it. V10 turns to face the scan point on the middle lane, drives there in one straight line and nudges the rest (`goToPoint`), so it arrives on the lane.
- **No sideways fix just before the obstacles.** If the OTV is already within 6 cm of the first lane (usually the lane it just scanned), it no longer turns 90°, moves a few cm and turns back. It turns exactly to +x and the lane drive steers it onto the line before column 1 (0.4 m away).
- **At most 4 nudges per stop and at most 2 small fixes per turn**, so it can't keep adjusting the same spot.
- **Learns how long the motors run before the OTV starts to move** (`stickMs`, friction): when a short burst or nudge doesn't move the OTV, every later one gets 30 ms more (up to 300 ms). V9's short corrections could twitch without moving, again and again.
- Turn tolerance 4° instead of 3° (`TURN_TOL`).
- Simulation: with motor friction, the full run takes 80 s instead of 134 s (V9), and the part from the parking spot to the end of the obstacles about half as long; without friction it is the same as V9 (78 s). Same clearance as V9, no collisions.

**New in V9** (V8 + a little more room for the arm):
- With V8 on the real OTV, the IR arm hit the box of the neighboring lane while driving past the obstacles. The IR arm has been removed. `ARM_REACH` is now **15 cm** (the 14 cm measured + 1 cm). In the lanes and under the limbo, the OTV drives 0.5 cm farther left than V8 (away from the arm). At the lane change nothing changes: the wheel corners (17 cm) already need more room than the arm.
- **`MARKER_ID` is 147** in all four files.

**New in V8** (V7 + Nav3 like the separate program):
- **The full run drives the limbo like the separate Nav3.** On the real OTV, the separate `Nav3_Destination_V5` got through the limbo, but `Full_Run_V5` almost hit it. Both use the same Nav3 code. The only difference is the learned motor difference (`trim`): the separate program starts from `TRIM_START` (0), the full run carried over what Nav1 and Nav2 learned. Under the limbo the marker is hidden and the OTV drives blind, kept straight only by `trim`, so a wrong value steers it into a side wall. V8 resets `trim` to `TRIM_START` at the start of Nav3, so the full run drives the limbo exactly like the separate program. In the simulation with 4-wheel skid steering, this kept the OTV about 9 cm from everything (without it: 3.5–6 cm).
- **Lines up before the limbo like the separate Nav3:** moves sideways onto the limbo line (within 3 cm), then turns exactly to +x (within 3°). V6/V7 drove a diagonal instead. When the obstacles were placed 25 cm farther than official, that diagonal hit a limbo side wall in 15 of 72 simulated runs. V8 and V5: none. If the OTV comes straight through lane 2, it is already on the line and still doesn't stop.
- **Nav2 ends at x ≈ 2.8** (was 2.7; later if the columns are farther than official, but never past 2.9), so the OTV has room to turn next to column 2.
- About 3 s slower than V7, still about 20% faster than V5 in the simulation (79 s vs 97 s; slow OTV 164 s vs 202 s).

**New in V7** (V6 + one safety change):
- **Exact again where the obstacles are.** For speed, V6 started driving into the obstacles while still up to 6 cm off the lane and 9° off, and let steering fix the rest while driving. That is fine in the simulation, but the real OTV (4 wheels, skid steering) fixes its heading more slowly while driving, so it could still be off when it reaches column 1. V7 is exact again from the first obstacle lane on: within 3 cm of the lane and 3° before driving into the obstacles, and 3° before moving sideways at the lane change (same as V5 and V3). The loose settings stay only away from the obstacles (driving to the scan point, Nav1, Nav3). Cost: about 2–5 s per full run in the simulation (76 s instead of 74 s; slow OTV 159 s instead of 154 s; V5: 97 s and 202 s).

**New in V6** (based on V5; nothing from V4). In the simulation the full run takes about 25% less time: 74 s instead of 97 s, and 154 s instead of 202 s on a slow OTV (0.08 m/s).
1. **Nav1 drives straight.** V5 steered to the camera's x = 0.5. The camera's x is a few cm off (raised marker), so when it said the OTV started at 0.44, the OTV drove diagonally the whole way. V6 holds the x it **started at**. Both spots are on the same line, and the camera error is about the same at both, so this is a straight line on the floor. In the simulation the OTV stayed within 1.5 cm of its line (V5: drifted 8 cm).
2. **Fewer stops everywhere:**
   - Turns before driving only need to be within 9° (`LOOSE_TOL`), because steering fixes the rest while driving. Turns before an ultrasonic check, the turn to face the site, and (V7) every turn in the obstacle area still need 3°.
   - Once the OTV has measured how fast it turns, each burst covers 95% of the turn (was 80%) and can be up to 3 s long. Most turns now take one burst.
3. **Faster obstacle scan.** It scans the **middle lane first**, then the **start row**. The rumbles are never in the start row, so that lane always has a box. If the middle lane also has something, the third lane must hold the last obstacle (one per row), so it is skipped. This happens about half the time (V5 skipped less often). Nav1 parks only about 15 cm from the middle lane, so the OTV drives onto it diagonally on the way to the scan point. It no longer stops to move sideways first. Nav2 alone: 52 s instead of 73 s.
4. **Straight from the obstacles to the limbo.** (V8 changed this part, see above.) Nav2 no longer stops exactly at its finish line. It drives past column 2 to x ≈ 2.7 and stops (no waiting, no nudges). Nav3 then drives **one diagonal** to the limbo line (no stop and no sideways move) and turns once to face +x. If Nav2 came through lane 2, the OTV is already on the limbo line and goes straight under the limbo without stopping.
5. **Safer lane drive:** the ultrasonic stop at the lane change now needs **two readings in a row that agree**. One bad reading could end the drive early. The OTV then nudged the rest of the way without steering and came within 2 cm of the rumbles in one simulated run (with noise).

**From V5:** the full course in one program, motor difference learning (`trim`, `TRIM_START`), no extra camera wait when the OTV hasn't moved.
**From V3:** Nav2 keeps its distance by measuring (scan point at x = 0.9, backs up if a box is closer than 25 cm, stops by the column 2 obstacle at the lane change), turns can't swing back and forth forever.
**From V2:** turns in bursts and stops with nudges (camera position only every 250 ms), ultrasonic fixed for WiFi, gap check before column 2.

---

## Quick checklist

1. ENES100 library **v6.2.4** installed, board set to **Arduino UNO R4 WiFi**
2. Our ArUco marker shows up in the Vision System's **"Seen markers"**, and that number matches `MARKER_ID`
3. `ROOM = 1201` (change it if we demo in another room)
4. Motor battery **off** while uploading
5. Arm servo on **A1**, bucket servo on **A2**. At 58 / 100 the arm is **higher than the mission site**; folded (123 / 0) the OTV is **lower than 18.4 cm** (the limbo)

---

## 1. Computer setup (once)

1. **Board package:** Tools → Board → Boards Manager → search "UNO R4" → install **Arduino UNO R4 Boards**.
2. **Library:** download ENES100 **v6.2.4** from enes100.umd.edu → unzip into `Documents/Arduino/libraries`. Delete any older ENES100 folder first, then restart the IDE.
3. **Open the code:** keep the folder names as they are (the Arduino IDE needs the folder and the `.ino` to have the same name).
4. **Select the board:** Tools → Board → **Arduino UNO R4 WiFi**, then pick its port.
5. Press **Verify (✓)** on each program. You should see "Done compiling".

---

## 2. The ArUco marker

The camera must see our marker, or **no program will move**. Arena Details requires:

- **4x4 dictionary.** In the online generator (chev.me/arucogen), choose 4x4 (250) or 4x4 (1000). The default "Original ArUco" will not work.
- **50–100 mm** square, with a **15 mm white border** all around.
- Glued flat on something **rigid**, centered on top of the OTV, not covered by wires, tape or glare.
- IDs **0–5** are not allowed (those are the arena corners).
- The code expects the marker center **5.5 cm behind and 1.5 cm left of the OTV center** (`MARKER_BACK`, `MARKER_LEFT`, measured). If you move the marker, measure again and update both in all four files.

**Check:** put the OTV in the arena and open the Vision System page (room 1201: `lx-enes100-5.eng.umd.edu:8080`).
- Our ID must appear in **System Printouts → "Seen markers"**. If it isn't 147, change `MARKER_ID` in **all four** files.
- With the OTV facing the limbo (+x), **Theta ≈ 0**. If it reads about +1.57, turn the marker 90° clockwise; about −1.57, 90° counterclockwise; about ±3.14, turn it 180°.

---

## 3. Wiring

| Arduino pin | Goes to | Job |
|---|---|---|
| 10 | L298N ENA | Right motors speed (PWM) |
| 9, 8 | L298N IN1, IN2 | Right motors direction |
| 5 | L298N ENB | Left motors speed (PWM) |
| 7, 6 | L298N IN3, IN4 | Left motors direction |
| 12, 11 | HC-SR04 TRIG, ECHO | Ultrasonic (front center, facing straight ahead) |
| A1, A2 | Arm servo, bucket servo | Arm up for the mission, folded for the obstacles and the limbo |
| 5V, GND | HC-SR04 VCC, GND | Ultrasonic power (**5 V, not 3.3 V**) |

All grounds (Arduino, L298N, sensor) must be connected together. The wiring is the same as V5.

---

## 4. Uploading and running

1. **Turn the motor battery off.** The program starts the moment the upload finishes.
2. Plug in USB and press **Upload (→)**. Wait for "Done uploading".
3. Put the OTV at its start position.
4. Turn the battery on. If the Arduino is powered by USB only, press the board's **reset** button instead.
5. The program connects to the Vision System and waits until it sees the marker, then it starts. **A few seconds of no movement at the start is normal.**
6. When it finishes, the OTV stays still. Press **reset** to run it again.
7. **Full run:** upload `Full_Run_V11` and put the OTV on spot A or B, like Nav1. It prints `Full run: start`, then the Nav1, Nav2 and Nav3 messages, and `Full run: done` at the end.

---

## 5. What each program does

**How all three move.** On the R4, the ENES100 library gets a new position from the Vision System only every **250 ms**, and it also arrives a bit late. So the code never turns or drives "until the camera says we're there", because that overshoots. Instead:
- **Turns** happen in bursts: turn for most of the remaining angle, stop, wait for a fresh position (`SETTLE_MS`), and repeat until within the tolerance. The first turn uses 80% bursts (the turning speed is still a guess). After that it uses 95%, so most turns take one burst.
- **Exact stops** (a lane line, the scan point, the lane-change point, the parking spot): drive normally until `APPROACH` (15 cm) away, stop, wait for a fresh position, then finish with short nudges.
- **Points that don't need an exact stop** (the end of Nav2, the corner before the limbo): drive there without stopping on the way.
- The code **measures the real turning and driving speed** during the run, so the bursts and nudges get the right length on their own. There is nothing to calibrate.

So **a short pause before each turn and each exact stop is normal.** That is the OTV waiting for a fresh position.

### Nav1 – Mission site
1. Raises the arm to the mission start position (`ARM_MISSION`, `BUCKET_MISSION`). It stays up until Nav2 has left the site.
2. Works out where the site is: on the spot we didn't start on (A at y = 1.5, or B at y = 0.5). Its x is taken from the camera's x at the start (both spots are on the same line, so the camera's small x error is the same).
3. Goes in a straight line to a point 35 cm past the parking spot, on the obstacle side, and turns there: facing +x if the site is below, −x if it is above, so the **right side (arm) faces the site**.
4. Faces the parking spot exactly (within 2°, only a few degrees from the final direction), then drives straight in along the site (backward if facing +x, forward if facing −x), steering so it stays on the line, and finishes with short nudges (within 3 cm). Then it straightens up. Parked: the site center is **26 cm to the right and 7.5 cm behind** the OTV center, where the mission code needs it.

### Nav2 – Obstacles
First, if it is parked next to the mission site (after the mission), it drives straight along the site toward the obstacles to x = 0.85, then folds the arm (`ARM_STOW`, `BUCKET_STOW`). The rumbles can't be driven over, so all three obstacles are avoided. By the arena rules there is **one obstacle in every row** (two boxes and the rumbles), so **every lane is blocked once** and the OTV always switches lanes once, in the 0.6 m gap between the two columns.

1. Drives onto the **middle lane** to the scan point (x = 0.9 m, about 50 cm in front of column 1). From Nav1's parking spot it does this diagonally, without stopping.
2. **Scans the lanes** with the ultrasonic: the middle lane, then the start row (always a box), and the third lane only if one of the first two showed nothing. If a box is closer than `MIN_SCAN_CM` (25 cm), it backs up before turning. After the first box it measures, it scans the remaining lanes `SCAN_ROOM` (45 cm) from that box.
3. Sorts each hit into column 1 (x ≈ 1.4) or column 2 (x ≈ 2.2). It also works out how far the real columns are from the official x (printed `columns are __ cm from the official x`) and moves the lane-change point by that much.
4. **Finds the rumbles even if the sensor can't see them** (they are low):
   - A lane with no hit (or the skipped lane) holds the remaining obstacle.
   - If both boxes are in the same column, that obstacle must be in the other column (rule: two in one column, one in the other).
   - Otherwise its column is unknown, so the OTV never uses that lane.
5. Drives a lane that is **blocked at column 2** (so open at column 1), stops in the gap, and moves sideways to a lane **blocked at column 1** (so open at column 2). This path always exists. Before driving into the obstacles it is within 3 cm of the lane and 3° of +x. In the gap it stops **by the ultrasonic** (two readings in a row must agree): when the column 2 obstacle ahead is about 20 cm away, which is the middle of the real gap. If the sensor can't see it (the rumbles), it uses the camera. While moving sideways it holds the x where it stopped.
6. **Checks again in the gap.** Column 2 is only about 20 cm ahead there, so the ultrasonic sees it clearly. If something is within `CLEAR_CM` (60 cm), the plan was wrong (a bad reading during the scan). It then moves to the third lane, but only if the scan saw that lane blocked at column 1, and checks again. If it can't confirm a lane is open, it stops in the gap instead of guessing.
7. Drives past column 2 and stops at x ≈ 2.8 m (later if the columns turned out farther than official, but never past 2.9). There is no exact stop here.

### Nav3 – Goal zone
1. Folds the arm (if it isn't already), so the OTV is 17.6 cm high and fits under the limbo. Sets `trim` back to `TRIM_START`, so it drives the same way whether it runs alone or in the full run.
2. Moves sideways to the **limbo line**, within 3 cm, then turns to face +x within 3°. The limbo line is the opening's center (y = 1.5), shifted left by half of (arm − wheels), so the arm and the left wheels have the same room to the side walls. If it came straight through lane 2, it is already on the line facing +x and goes on without stopping.
3. Drives straight under the limbo, steering onto the limbo line.
4. **If the limbo rod hides the marker**, the OTV keeps driving straight and estimates its x from the speed it measured before. It stops waiting if the marker stays hidden for more than 40 cm.
5. Stops at x = 3.7 m (middle of the goal zone).

---

## 6. First test run: what to watch

| Program | Watch for | If it goes wrong |
|---|---|---|
| All | Turns in 1–2 bursts with short pauses | Swings back and forth many times → lower `TURN_SPEED`. |
| Nav1 | Drives a straight line to the site | Still slanted → copy the printed `motor trim` into `TRIM_START` (next row). The OTV stops within about 3 cm of its parking spot. |
| Nav1 | Turns about 35 cm from the parking spot, then drives straight in along the site | Stops with the bucket over the near-left plot. Too far from the site → lower `PARK_SIDE`; too close → raise it. Bucket too far forward/back → change `PARK_BACK`. |
| Nav2 | After the mission: drives straight away from the site, then folds the arm | The arm must not touch the site while the OTV drives along it. |
| All | Printed `motor trim __` at the end | Copy the number into `TRIM_START` in **all four** files and upload again: the OTV then drives straight from the start. Use the number from a run that drove a lot (Full run or Nav2). If it changes a lot from run to run, leave `TRIM_START` at 0. |
| Nav2 | `ultrasonic __ cm`, printed while it drives straight or scans | A number → the sensor works. `ultrasonic no echo` over and over → section 7. Nothing prints while it turns or moves sideways (the sensor isn't used then). |
| Nav2 | Printed `lane _ dist __ cm, hit at x = ...` | A lane blocked at column 1 reads about 40 cm (hit x ≈ 1.40), at column 2 about 120 cm (hit x ≈ 2.20). **Two lanes only is normal** (the third is skipped when the first two both have something). `no echo` on every lane → section 7. |
| Nav2 | The planned lanes (printed `lane _ then _`) | The first lane should be blocked at column 2, the second at column 1. |
| Nav2 | Gap check (printed `lane _ is clear, going on`) | Normal. `lane _ is blocked at column 2` means the scan was wrong. It tries the third lane or stops; then check the `hit at` numbers. |
| Nav3 | Lines up before the limbo | It moves sideways onto the limbo line and turns to +x about 50 cm before the limbo (no stop if it came through lane 2). Then it should drive straight through the middle of the opening. |
| Nav3 | Distance to the limbo side walls | Should be about 13 cm on each side. Much closer → check that the arm is folded, and `ARM_REACH`, `HALF_WIDTH`, `MARKER_BACK`. |

**Still too slow?** The rest of the time is mostly the driving itself. You can raise `DRIVE_SPEED` to 230 and `TURN_SPEED` to 190 (in all four files). In the simulation that passed every test and saved another 10% (154 s → 138 s on a slow OTV). Try it on the arena before the real demo.

---

## 7. Troubleshooting

| What you see | Likely cause | Fix |
|---|---|---|
| Doesn't move at all | Not connected, or camera can't see the marker | System Printouts should say "The Harvesters has connected", and ArUco Visible should be YES. Is the battery on? |
| Drives the wrong way, gets more and more lost | Marker rotated on the OTV | Redo the Theta check in section 2 |
| Stops in the middle of a run | Short pauses (about 0.5 s) before turns and exact stops are normal. A long stop: marker hidden (glare, arm, cable), or something within 12 cm ahead | Watch ArUco Visible |
| Prints "saw fewer than 2 obstacles" or "no path found" | Ultrasonic not reading the boxes | The OTV stops safely at the scan point. See "Ultrasonic not seeing the obstacles" below |
| Prints "no safe lane left, stopping" or "blocked too, stopping" | The scan misread a lane; the gap check caught it | The OTV stops safely in the gap. Check the `lane _ dist` numbers from the scan |
| Positions all seem a few cm off | Marker offset wrong | Re-measure `MARKER_BACK` |
| Passes close to the boxes in Nav2 | Check which part is close and when (turning, sideways, driving the lane). If the printed `motor trim` is large or changes a lot between runs, the learned motor difference may be off | Run once with `K_TRIM = 0` and `TRIM_START = 0` (no motor learning, drives like V3). If that is wider, keep `K_TRIM` at 0 |
| Prints "WARNING gap too small for the arm" | `ARM_REACH` too large | Re-measure the arm |
| Stuck under the limbo | Marker hidden for more than 40 cm | Start Nav3 farther back, or raise `BLIND_MAX` |

### Ultrasonic not seeing the obstacles

The boxes are tall and flat, so a working sensor sees them easily. If Nav2 prints `no echo` (or "saw fewer than 2 obstacles"), the problem is almost always wiring, power or which way the sensor points:
1. Sensor **VCC on 5 V** (not 3.3 V) and **GND** connected. If its 5 V comes from the CPT converter or the breadboard rail, the battery must be on.
2. **TRIG on pin 12, ECHO on pin 11** (swapped is the most common mistake), every jumper pushed in.
3. Still nothing → try another HC-SR04.

The code side is already handled: the ENES100 WiFi task can no longer interrupt the echo timing (`vTaskSuspendAll` while measuring, at most 30 ms), and readings are at least 60 ms apart (`PING_GAP_MS`), as the HC-SR04 needs. Mount it facing **straight ahead and level**, with nothing (arm, wheels, marker paper) within about 15° of its beam.

---

## 8. All settings

When you change a value, **change it in every file that has it** (including `Full_Run_V11`), then upload again.

| Setting | Value | In | What it is |
|---|---|---|---|
| `MARKER_ID` | 147 | all | our ArUco ID |
| `ROOM` | 1201 | all | Vision System room |
| `MARKER_BACK`, `MARKER_LEFT` | 0.055 m, 0.015 m | all | marker center is this far behind and left of the OTV center (**measured**) |
| `ARM_PIN`, `BUCKET_PIN` | A1, A2 | all | arm and bucket servos |
| `ARM_MISSION`, `BUCKET_MISSION` | 58, 100 | Nav1 | arm up, bucket level: driving to the site (= `ARM_UP`, `BUCKET_HOLD` in the mission code) |
| `ARM_STOW`, `BUCKET_STOW` | 123, 0 | Nav2, Nav3 | arm folded down: obstacles and limbo |
| `DRIVE_SPEED`, `TURN_SPEED` | 200, 170 | all | motor PWM (0–255); 230, 190 to go faster (section 6) |
| `TURN_TOL` | 0.07 rad | all | precise turn (~4°): before ultrasonic checks, facing the site, before the limbo |
| `LOOSE_TOL` | 0.15 rad | all | turn before driving (~9°) away from the obstacles: steering fixes the rest |
| `BIG_ERR` | 0.50 rad | all | more than ~30° off while driving: stop and turn first |
| `K_HEADING` | 100 | all | steering strength. Raise it if the OTV drifts, lower it if it wiggles |
| `K_TRIM` | 50 | all | how fast the left/right motor difference is learned |
| `TRIM_START` | 0 | all | starting motor difference: copy the `motor trim` printed at the end of a run |
| `LOOKAHEAD` | 0.3 m | all | steer toward a point this far ahead on the line |
| `SETTLE_MS` | 500 ms | all | after stopping, wait this long for a fresh camera position. Don't lower it (350 ms failed in the simulation) |
| `APPROACH` | 0.15 m | all | drive normally until this close to an exact stop, then finish with nudges |
| `MISSION_X`, `MISSION_Y_TOP`, `MISSION_Y_BOTTOM` | 0.5, 1.5, 0.5 | Nav1 | spots A and B (Arena Details) |
| `PARK_SIDE`, `PARK_BACK` | 0.26 m, 0.075 m | Nav1 | parked: site center this far to the right of / behind the OTV center (**measured**) |
| `PARK_RUN` | 0.35 m | Nav1 | turn this far from the parking spot, then drive straight in |
| `LEAVE_X` | 0.85 m | Nav2 | after the mission, drive straight along the site to here before folding the arm and turning |
| `PARK_TOL` | 0.03 m | Nav1 | within 3 cm of the parking spot counts as arrived |
| `START_X_TOL` | 0.15 m | Nav1 | use the start x as the site's x if the camera puts it within 15 cm of x = 0.5 |
| `ARM_REACH` | 0.20 m | Nav2, Nav3 | OTV center to the farthest point of the folded arm (18.5 cm right, 6.5 cm back; **measured**) |
| `HALF_WIDTH` | 0.105 m | Nav2, Nav3 | OTV center to outside of the left wheels (**measured**) |
| `TURN_R` | 0.16 m | Nav2 | OTV center to farthest corner, arm not counted (**measured**) |
| `FRONT` | 0.10 m | Nav2 | OTV center to the ultrasonic sensor |
| `LANES` | 0.5, 1.0, 1.5 | Nav2 | obstacle rows (Arena Details) |
| `COL1_X`, `COL2_X` | 1.5, 2.3 | Nav2 | obstacle columns (Arena Details); used to sort hits and to place the lane change |
| `SCAN_X` | 0.9 m | Nav2 | where the lanes are checked |
| `SCAN_ROOM` | 0.45 m | Nav2 | after measuring a column 1 box, scan the other lanes this far (OTV center) from it |
| `SCAN_TOL` | 0.06 m | Nav2 | within 6 cm of a lane is enough to scan it and to start driving in (steering fixes the rest) |
| `LANE_TOL` | 0.03 m | Nav2 | within 3 cm of a lane line (driving between the obstacles) |
| `MIN_SCAN_CM` | 25 cm | Nav2 | at the scan point, a box closer than this makes the OTV back up before turning |
| `PAST_OBSTACLES_X` | 2.9 m | Nav2 | a hit before this is an obstacle; farther is the limbo, log or wall |
| `NAV2_END_X` | 2.8 m | Nav2 | Nav2 ends here (rear about 25 cm past column 2); later if the columns are farther, never past 2.9 |
| `REPORT_MS` | 500 ms | Nav2 | how often the ultrasonic reading is printed |
| `PING_GAP_MS` | 60 ms | Nav2 | minimum time between two ultrasonic readings (HC-SR04 datasheet). Don't lower it |
| `SAFETY_CM` | 12 cm | Nav2 | backup emergency stop distance. Keep it at 15 or less (column 2 is about 20 cm ahead at the lane change) |
| `CLEAR_CM` | 60 cm | Nav2 | gap check: nothing within 60 cm means the lane is open |
| `LIMBO_Y` | 1.5 | Nav3 | center of the limbo opening |
| `LANE_TOL` (Nav3) | 0.03 m | Nav3 | within 3 cm of the limbo line counts as lined up |
| `DEST_X` | 3.7 m | Nav3 | Nav3 stop line |
| `BLIND_MAX` | 0.4 m | Nav3 | farthest to drive while the marker is hidden |

---

## 9. Limits and assumptions

- **Arm height:** raised, the arm passes **over** the mission site (end of Nav1, start of Nav2). Folded, the OTV is 17.6 cm high and passes **under** the limbo rod (18.4 cm): only 8 mm to spare, so the arm must be folded in Nav3.
- **Arm shape:** the arm can't be removed, but the code folds it for the obstacles (reach about 20 cm, `ARM_REACH`). Driving to the site it is up (about 27 cm), which is fine there: nothing but the site is near, and the arm passes over it.
- **Mission site placement:** the site can be up to 5 cm from its official spot, and Nav1 parks relative to the official spot, so the parked position can be a few cm off from what you measured.
- **Full run + mission code:** paste the mission code into `doMission()`. Use the servos that are already attached (`arm`, `bucket`) instead of attaching them again, and finish with the arm up (`moveArm(ARM_MISSION, BUCKET_MISSION)`), because Nav2 drives along the site before it folds the arm.
- **Rumbles:** always avoided. The plan relies on the arena rules (one obstacle per row; two in one column, one in the other; the rumbles never in the start row).
- **Nav2 alone:** start it where Nav1 stops (or on spot A or B). The scan order uses that to know the start row. Started somewhere else, it still works but may scan all 3 lanes.
- **Messages** like `Nav2: lane 0 dist 25.00 cm, hit at x = 1.40` print on the Vision System page and help with tuning. They are hidden during the official demo, which is normal.

## 10. Testing done

All four programs compile with a desktop compiler and stand-in Arduino/ENES100 files (press Verify in the Arduino IDE too). They were run in a computer simulation of our OTV on the official arena: CAD body plus the measured arm (IR sensor 14 cm right-rear), marker 6 cm behind the center, MS5 motor wiring. The camera gives a position every 250 ms with 100–200 ms delay. The simulation also had the limbo side walls, rod and log, and touching the rumbles counted as a collision. It covered every legal obstacle layout, both start spots and several start headings.

**V11** (measured sizes: folded arm 20 cm, wheels 10.5 cm, marker 5.5 cm back and 1.5 cm left), full run with the limbo hiding the marker, 72 runs each, all finished, no collisions (with the mission site too): normal 89 s (closest 9 cm); noise 97 s; motor friction 92 s; friction + noise + skid steering 118 s (5.6 cm); one motor 15% weaker 94 s; weak motor + skid steering + noise 104 s (5.9 cm); slow OTV + friction 189 s; obstacles 15 cm closer / farther; marker 20 cm high (4.3 cm); 200 ms camera delay. About 10 s more than V10, from the arm moves and the more exact parking (the mission itself is not counted). Nav1 alone, 330 runs: parked within 3 cm sideways and 4.5 cm along the site (usually within 1 cm and 3 cm), never touched the site, 16–20 s (up to 33 s with friction + noise + skid steering, 40 s on a slow OTV). Nav2 alone (starting where Nav1 parks): 192 runs, no collisions, at least 5 cm from every obstacle (arm at least 7.6 cm; 3.9 cm with a 20 cm high marker). Nav3 alone: every run reached the goal zone.

**V10**, full run with the limbo hiding the marker, 72 runs each, all finished, no collisions: normal 78 s (closest 8.6 cm); motor friction 80 s (V9: 134 s); friction + noise + skid steering 106 s (V9: 145 s); slow OTV + friction 166 s (V9: 224 s); noise 87 s (6 cm); obstacles 15 cm closer / farther, marker 20 cm high. Nav2 alone: 192 runs, no collisions, at least 7 cm from every obstacle (arm at least 10 cm). Nav1 parks within 3.6 cm.

**V9** (arm room 15 cm), full run with the limbo hiding the marker, 72 runs each: all finished, no collisions, closest 8.5 cm (noise 7 cm, slow OTV 6 cm). Nav2 alone: arm at least 11.3 cm from the obstacles. Same times as V8 (79 s; slow OTV 164 s).

**V8** (Nav3 like the separate program), full run: 72 runs each with the limbo rod hiding the marker, all finished in the goal zone, no collisions: normal 79 s (closest 8 cm), slow OTV 164 s (6 cm), noise 88 s (6 cm), one motor 15% weaker 82 s, 4-wheel skid steering 82–87 s (9 cm), obstacles 15 cm closer / farther (8–9 cm), 25 cm farther (3.5 cm; V5 4 cm; V7 hit a limbo wall in 15 runs), marker 20 cm high (4 cm), 200 ms camera delay. Nav2 alone: 192 runs, no collisions, at least 6 cm from every obstacle.

**V7** (Nav2 exact again in the obstacle area), full run: 72 runs each, all finished, no collisions: normal 76 s (closest 8 cm), slow OTV 159 s (6 cm), noise 85 s (6 cm). Nav2 alone: same clearance as V6 (arm at least 11 cm from the obstacles, 7.5 cm with a 20 cm high marker); with a slow OTV the body stays 8.5 cm away (V6: 5 cm).

**V6 vs V5, full run** (72 runs per row, all finished in the goal zone, no collisions in either version):

| Condition | V5 time | V6 time | V6 closest to any obstacle |
|---|---|---|---|
| Normal | 97 s | 74 s | 8 cm |
| Slow OTV (0.08 m/s) | 202 s | 154 s | 6 cm |
| Fast OTV (0.3 m/s) | 78 s | 56 s | 8 cm |
| Noise: camera dropouts, position noise, bad ultrasonic readings | 110 s | 83 s | 7 cm |
| Slow OTV + noise | 225 s | 172 s | 6 cm |
| Columns 15 cm closer / farther than official | 97 s | 75 s | 9 / 7.5 cm |
| Rumbles seen as solid | 89 s | 67 s | 9 cm |
| One motor 15% weaker | 104 s | 78 s | 8 cm |
| 200 ms camera delay | 96 s | 74 s | 8 cm |
| Limbo rod hides the marker | 97 s | 74 s | 8 cm |
| Marker 20 cm high (bigger camera error) | 98 s | 73 s | 4 cm |
| Dead ultrasonic | stops safely | stops safely | 26 cm |

V6 stays about as far from the obstacles as V5 (within about 1 cm). Nav2 alone: no collisions in 192 runs (with and without noise), at least 6 cm from every obstacle. Nav1 parked within 3–5 cm of its spot in every run, and Nav3 reached the goal zone in every run, including when the limbo hid the marker. The simulation is simplified, so always test on the real arena.
