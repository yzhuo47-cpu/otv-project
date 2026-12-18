# MS7 Final Run V26 – The Harvesters

One program for the MS7 final performance: **navigation + Mission II and III**.

- Navigation = `Full_Run_V24` from **MS6_Navigation_V24** (the same code).
- Mission = the team's mission code (Mission II: plant the seed, Mission III: collect rocks). Mission I is not done.

**New in V26** (navigation V24, same as V25):
- **Backs up 7.3 cm instead of 7.5** between Mission II and Mission III (`PLOT_SPACING_CM = 7.3`). It backs up in short pulses and checks the Vision System after each one; the last pulse usually carries it a bit past the target, so it stops a little earlier now. Everything else is the same as V25.
- Check on the arena: after backing up, the bucket should be right above the rock plot. Still too far back → lower it a little more; not far enough → raise it.

**From V25** (navigation V24):
- **Turns and scans 5 cm closer to the start** (`TURN_X` and `SCAN_X` 0.85 m instead of 0.9): going to the site and leaving it, the OTV nearly touched the first box (column 1, middle row) where it turns. Near the start wall the camera reads x 10–15 cm too small, so the OTV was really closer to that box than it thought. Now it has 5 cm more room there. The route and the parking are the same.
- If the arm is still close to the first box there, lower `TURN_X` and `SCAN_X` a little more (keep them equal).

**From V24** (navigation V23):
- Limbo line **6 cm** left of the middle instead of 8 (`LIMBO_LEFT = 0.06`): it keeps room on both sides whether the camera is exact (arm side 19.5 cm, left wheels 7.5 cm) or off by 13 cm as in the tests (6.5 cm / 20.5 cm).

**From V23** (navigation V22):
- **Limbo line 8 cm more to the left** (`LIMBO_LEFT = 0.08`): in the real tests (V16, V18) the OTV ended at the right-side limbo wall, next to the log. Near the limbo the camera most likely reads y a bit too high. Watch the gaps when it passes the limbo: left wheels close to the left wall → lower `LIMBO_LEFT`; arm close to the right wall → raise it.
- **Fewer turns before the limbo:** already within 6 cm of the limbo line (coming from the top row), it doesn't move sideways and turn; it steers onto the line while driving in.

**From V22** (navigation V21):
- **Safer lane change:** in the real test (video, Dec 10) the OTV moved sideways too early, still next to the column 1 box of the lane it was moving into, drove into the end of that box and kept pushing. The lane change was placed 18 cm in front of the column 2 box ahead, planned from the official columns; a box standing closer than official makes it stop too early.
  - Now it stops in the middle of the gap the scan really **measured** between the two boxes. If the gap is too small, it prints `Nav2: not enough room between the boxes to change lanes, stopping` and stops before the obstacles.
  - Before moving sideways it faces that way and checks with the ultrasonic that the way is free (`Nav2: something __ cm ahead, can't move sideways`: it stops instead of pushing).
  - Boxes on their crosses: nothing changes. **When you practice, put every box on its cross on the floor.**

**From V21** (navigation V20):
- **Parking distance corrected for the camera:** in the real test the right wheels touched the mission site box, even when the OTV drove in straight. The plan was a 6.6 cm gap (26 cm center to center − 8.9 cm half box − 10.5 cm to the wheels), so next to the site the camera is about 6.6 cm off. New setting `CAM_FIX = 0.066`: Nav1 aims 6.6 cm farther (by the camera), which is really 26 cm, the spot where the mission works.

**From V20** (navigation V19):
- **Straighter approach to the mission site:** in the real test the OTV reached the turning point far from the parking line, aimed straight at the parking spot, came in at a big angle and its front corner hit the site. Now, if it is more than 6 cm off the line at the turning point, it moves sideways onto the line there first, and driving in it points at most 8° off the parking direction.

**From V19** (navigation V18):
- **Straighter limbo approach:** in the real test the OTV came to the limbo at an angle and the arm hit a side wall. The turn after lining up can leave the real OTV several cm off the limbo line, and it then steered back at a big angle. Now it lines up once more if it is more than 5 cm off, and steers toward the line at most 8°.

**From V18** (navigation V17):
- **Middle row centered:** in the real test of V17 the left side nearly touched a box in the middle row. V17 left 7.75 cm on the left and 13.25 cm on the arm side there. Now both sides get 10.5 cm (the 2 cm extra shift to the left is removed, and the lane uses the arm's measured 18.5 cm to the side).

**From V17** (navigation V16):
- **More room in the outer rows:** in the real test (V11, second run) the OTV drove past column 2 in the top row too close to the middle row's box, on the arm side. The camera sees the 17 cm high marker pushed toward the walls, so in the outer rows the OTV really drives a few cm toward the middle row. The outer rows have the wall on one side and no obstacles there, so the OTV now drives in the middle between the wall and the middle row: about 22 cm on each side instead of 10.

**From V16** (navigation V15):
- **Lane change placed by the ultrasonic:** in the real test (V12) the OTV moved sideways into the start row too early, right after the column 1 box, and the bucket scraped it. The camera sees the 17 cm high marker a bit shifted, so the scan thought the columns were about 10 cm closer than they are. Now, when there is a box at column 2 ahead, the OTV stops by the ultrasonic distance to it (forward or back), so the camera error doesn't matter.

**From V15** (navigation V14):
- **Safer lane change:** in the real test (V12) the OTV stopped near the edge of the new lane, turned too far while turning back to face forward, and the bucket hit the column 2 box. Now it checks that it really reached the lane (one more try if not), then turns back in two steps of about 45°, so the arm can't swing around toward column 2.

**From V14** (navigation V13):
- **Parking too close, fixed:** the real OTV doesn't turn exactly around its center, so the big turn before driving in along the site moved it sideways, and it drove in on a line that was already too close. Now it turns first, then aims from where it really is. It also turns farther from the site (x = 0.9, `TURN_X`).
- **Lane change:** the ultrasonic can now only make the OTV stop sooner, never drive farther (bad readings sent it up to 10 cm too far before).

**From V13** (fixes from the first real test of MS7_Final_Run_V11, Dec 8):
- **The arm folds only after the OTV has left the site.** In the test it parked too close to the site, so Nav2 thought it was not parked next to the site and folded the arm right there. Now it always leaves first ("Nav2: leaving the mission site").
- **More exact parking:** Nav1 stops 15 cm before the spot and faces it again before the last part. It prints how far it parked from the planned distance ("Nav1: parked … cm"; below 0 = too close).
- **More room on the arm side in the lanes:** within 3 cm of the lane before driving in (was 6 cm), and 2 cm farther left (`EXTRA_LEFT`). (The 2 cm was removed again in V18.)

**From V12:** Mission III scoops the rocks **3 times** (`ROCK_SCOOPS`). MS7_Final_Run_V11 to V25 are kept as backups.

| Program | What it does | Start the OTV | It stops when |
|---|---|---|---|
| `MS7_Final_Run_V26` | Nav1 → Mission II → back up one plot → Mission III → Nav2 → Nav3 | Spot A or B in the landing zone | x = 3.7 m (goal zone), or earlier if Nav2 stops for safety |

To test one part alone, use the navigation-only programs in **MS6_Navigation_V24** (`Nav1_MissionSite_V24`, `Nav2_Obstacles_V24`, `Nav3_Destination_V24`, `Full_Run_V24`) or the separate mission code. Their README explains the navigation and all its settings.

---

## Quick checklist

1. ENES100 library **v6.2.4** installed, board set to **Arduino UNO R4 WiFi**
2. `MARKER_ID = 147` matches the Vision System's **"Seen markers"**, `ROOM = 1201`
3. Arm servo on **A1**, bucket servo on **A2**
4. Motor battery **off** while uploading
5. Test `Nav1_MissionSite_V24` first: when it stops, the bucket should be above the **near-left plot** (the orzo)

---

## What happens, in order

| Step | What the OTV does | About |
|---|---|---|
| Nav1 | Arm up in the mission start position (`ARM_UP`, `BUCKET_HOLD`), drives to the site and parks: site center 26 cm to its right, 7.5 cm behind its center | 17–35 s |
| Mission II | Bucket into the orzo, scoops a hole (the bean drops in), lifts, pours the orzo back over it, arm back up | 7 s |
| Back up | Short full-power pulses backward until it has moved `PLOT_SPACING_CM` (7.3 cm; usually a bit more, because of the last pulse): the bucket is now above the near-right plot (rocks) | 2–3 s |
| Mission III | Bucket into the rocks, scoops, lifts. Done 3 times (`ROCK_SCOOPS`): before each extra scoop the bucket opens again above the rock plot, then scoops the same way. After the last scoop the bucket stays tilted so the rocks stay in | 13 s |
| Nav2 | Drives straight along the site away from it (to x = 0.85), **then** folds the arm (123 / 0), then gets past the 3 obstacles | 40–55 s |
| Nav3 | Lines up with the limbo (once more if the turn left it off the line), then under the limbo (arm folded: 17.6 cm < 18.4 cm) into the goal zone | 15–25 s |

The whole run takes about **115–120 s** (5 minutes allowed).

---

## What changed when the two programs were put together

Both parts are kept as they were. Only what clashed was changed:

1. **One set of motor functions.** The mission code's `driveBackward()`, `stopMotors()` and `motorsOff()` were replaced by the navigation's `setMotors()` and `stopMotors()` (same pins).
   - Two functions called `stopMotors()` would not compile.
   - The navigation sets the motor speed with `analogWrite`. On the R4, `digitalWrite` may not work on a pin that `analogWrite` already used, so backing up could fail.
   - In `backUp()`, `driveBackward()` became `setMotors(-255, -255)`: both sides backward at full power, the same as before.
2. **Servos are attached once**, in `setup()`, the same way as the mission code (`bucket.attach(BUCKET_PIN)`). The navigation's `moveArm()` uses `write()`, the same as `moveServo()`.
3. **One set of arm angles**: the mission code's (`ARM_TOUCH`, `ARM_UP`, `BUCKET_HOLD` …). Nav1 drives in the mission start position (`ARM_MISSION = ARM_UP`, `BUCKET_MISSION = BUCKET_HOLD`), so the bucket is now at 105 while driving (the old Mission V4 had 100). Change `ARM_TOUCH` and all arm angles follow, as in the mission code.
4. **After the mission**, `moveArm()` reads where the servos are (`arm.read()`), and the OTV takes a fresh position (`look()`) before Nav2.
5. **Names in `backUp()`**: its local `x`, `y`, `moved` became `mx`, `my`, `backed`, because the navigation already uses `x`, `y` and `moved` for its own values. Same logic.
6. **Removed**: the 3 s wait at the start (the navigation never had it) and the wait for `isConnected()` (not needed: the navigation already waits until the camera sees the marker).

---

## Settings you may need to change

| Setting | Now | What it does |
|---|---|---|
| `PARK_SIDE`, `PARK_BACK` | 0.26 m, 0.075 m | Where Nav1 parks: site center to the right of / behind the OTV center. Measured where the mission works; leave them. Bucket too far forward/back → change `PARK_BACK` |
| `LIMBO_LEFT` | 0.06 m | Limbo line this much left of the middle. Both side gaps at the limbo should be about the same: left wheels too close → lower it; arm too close → raise it |
| `CAM_FIX` | 0.066 m | Camera error next to the site. Gap between the right wheels and the box should be about 6.6 cm: too close → raise `CAM_FIX` by the cm it is off; too far → lower it |
| `PLOT_SPACING_CM` | 7.3 | How far to back up from the orzo plot to the rocks plot (measured by the Vision System; was 7.5, the last pulse goes a bit past) |
| `ROCK_SCOOPS` | 3 | How many times Mission III scoops the rocks (1 = once, the same as V11) |
| `ARM_TOUCH` | 78 | Bucket just touches the orzo; `ARM_UP`, `ARM_DOWN`, `ARM_POUR`, `ARM_COVER` follow from it |
| `BUCKET_HOLD`, `BUCKET_SCOOP` | 105, 0 | Bucket level / bucket scooping |
| `ARM_STOW`, `BUCKET_STOW` | 123, 0 | Arm folded for the obstacles and the limbo (OTV 17.6 cm high) |
| `TRIM_START` | 0 | Copy the printed `motor trim` here so the OTV drives straight at once |

All other settings: see the MS6_Navigation_V24 README, section 8.

---

## Check on the real OTV

- **Parking distance:** the right wheels should stop about 6.6 cm from the box. If not, change `CAM_FIX`, or measure it exactly with `Park_Check_V24` (in MS6_Navigation_V24, see its README, section 6b), then put the number into this program too.
- **Messages to write down** (Vision System page): `Nav1: parked … cm` (how far from the planned distance to the site; below 0 = too close) and `Nav2: columns are … cm from the official x`. With these numbers the next fix can be exact.
- **3 scoops or 1:** the bucket holds one bucketful at most, so 3 scoops can't give 3 times the rocks. They help if one scoop comes up half empty: the next try can fill the bucket. Run Mission III with `ROCK_SCOOPS = 1` and `= 3`, weigh the rocks, and keep the setting that gets more.
- **Rocks while folding:** after Mission III the bucket holds the rocks (arm up, bucket at 0). After leaving the site, Nav2 lowers the arm to 123 with the bucket still at 0. Check that the rocks stay in the bucket.
- **Backing up:** `backUp()` uses short 80 ms pulses (tuned on the arena). If the OTV doesn't move (for example, with a low battery), it gives up after 15 s. Mission III would then scoop the orzo plot again.
- **Parking:** the site can be placed up to 5 cm from its official spot, and Nav1 parks relative to the official spot. So the bucket can be a few cm off.

---

## Testing done

The program compiles with a desktop compiler and stand-in Arduino/ENES100/Servo files (press Verify in the Arduino IDE too). It was run in the same simulation as V11:

- Every legal obstacle layout, both start spots and several start headings.
- The mission site, the limbo hiding the marker, and the measured OTV sizes.

**V26:** same as V25 except the back-up distance: normal, noise, marker 17 cm high: 216 runs, all finished, no collisions, normal 113 s.

**V25:** 12 conditions × 72 runs (normal, noise, skid steering + slow start, weak motor + noise, marker 17 and 25 cm high, 200 ms camera delay, turning off center, slow motors, site 5 cm off, columns 10 cm off, column 1 15 cm closer + marker 17 cm high): all 864 finished, no collisions, normal 113 s. Closest part to the first box (practice layout): 4.5 cm more than V24 in every case.

**V24:** normal, noise, marker 17 cm high, camera 12 cm off near the limbo: 288 runs, all finished, no collisions, normal 114 s.

**V23:** the same 12 conditions × 72 runs plus the camera reading y 12 cm too high near the limbo: all 936 finished, no collisions, normal 112 s. With the camera 15 cm off near the limbo, Nav3 alone: V22 hit the right wall in every run, V23 kept 6 cm.

**V22:** 12 conditions × 72 runs (normal, noise, skid steering + slow start, weak motor, marker 17 and 20 cm high, turning off center, columns 5 cm off both ways, camera delay 200 ms, site placed 5 cm off, slow motors), all 864 finished, no collisions, normal 114 s, closest 9.8 cm (same as V21). Column 2 placed 15 cm closer: V21 collided in all 72 runs; V22 never hit a box (the rumbles, also placed 15 cm off and invisible to the ultrasonic, were touched in 12).

**V21:** 6 conditions × 72 runs (normal, noise, skid steering, weak motor, marker 17 cm high, turning off center), all 432 finished, no collisions, normal 113 s. With the camera error from the real test (6.6 cm toward the site): V20 touched the box in all 144 runs, V21 finished all 144; Nav1 alone left 4.1–8.6 cm between the wheels and the box.

**V20: 15 conditions × 72 runs (the 11 below, plus the OTV turning 4–6 cm off its center, the site placed 5 cm off, and the camera error from the 17 cm high marker): all 1080 finished in the goal zone, no collisions.** Normal 114 s, closest 9.7 cm (V17: 6.9 cm). With the camera error: 6.4 cm. Normal 108 s: arm at least 12.3 cm from the obstacles, left wheels 7.4 cm. Tightest: marker 20 cm high, 3.6 cm; weak motor + skid steering + noise, 3.1 cm. With noise, 360 more runs: none within 3 cm. Add about 4 s on the real OTV (servo moves).

**V11 (1 scoop), full run, 72 runs per condition: all 792 finished in the goal zone, no collisions.** The simulation moves the servos a little faster than the real OTV, so add about 4 s to these times.

| Condition | Average time | Closest to an obstacle |
|---|---|---|
| Normal | 98 s | 9 cm |
| Noise (camera dropouts, position noise, bad ultrasonic readings) | 106 s | 0.5 cm (see below) |
| One motor 15% weaker | 103 s | 9 cm |
| Weak motor + skid steering + noise | 113 s | 4 cm |
| Friction + noise + skid steering | 142 s | 5 cm |
| Slow OTV + friction | 211 s | 8 cm |
| Obstacles 15 cm closer / farther | 98 s | 9 cm |
| Marker 20 cm high | 96 s | 4 cm |
| 200 ms camera delay | 98 s | 9 cm |

- **Friction (motors need 80 ms to get going):** it still finished, in 114 s. But the 80 ms pulses in `backUp()` didn't move the simulated OTV, so it gave up after 15 s (see "Check on the real OTV").
- **Lane change** (fixed in V14): with noise, V11–V13 came within 3 cm of an obstacle in about 1 run in 100, when two of the three ultrasonic readings were wrong.

The simulation is simplified, so always test on the real arena.
