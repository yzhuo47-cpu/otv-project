// Park check (V24): put the OTV by hand where the mission works (site center really 26 cm to its right),
// and read on the Vision System page what the camera says, and the CAM_FIX that matches it.
// Put that CAM_FIX into Nav1, so Nav1 parks exactly where you put the OTV.
// The motors are never turned on.
#include "Enes100.h"

// ===== Settings (the same as in the navigation programs) =====
const int MARKER_ID = 147;    // ArUco ID on our OTV
const int ROOM      = 1201;   // room of the Vision System
const float MARKER_BACK = 0.055;  // m: marker center is 5.5 cm behind the OTV center (measured) ...
const float MARKER_LEFT = 0.015;  // m: ... and 1.5 cm to its left (measured)
const float MISSION_Y_TOP    = 1.5;   // spot A (official)
const float MISSION_Y_BOTTOM = 0.5;   // spot B (official)
const float PARK_SIDE = 0.26;         // real distance where the mission works (measured)
const float CAM_FIX   = 0.066;        // what Nav1 uses now

float x, y, theta;   // OTV center (not the marker) and heading

void setup() {
  Enes100.begin("The Harvesters", SEED, MARKER_ID, ROOM);
}

// Every second: where the camera says the site center is, seen from the OTV
void loop() {
  delay(1000);
  if (!Enes100.isVisible()) { Enes100.println("Park check: marker not visible"); return; }
  readCenter();
  float siteY = (y < 1.0) ? MISSION_Y_BOTTOM : MISSION_Y_TOP;   // the site next to us (official y)
  // The site is to the OTV's right: the right direction is (sin(theta), -cos(theta))
  float right = (0.5 - x) * sin(theta) - (siteY - y) * cos(theta);
  // The OTV really is at PARK_SIDE, so the camera's error here is (right - PARK_SIDE): that is CAM_FIX
  Enes100.println("Park check: camera says", right * 100, "cm -> CAM_FIX =", (right - PARK_SIDE) * 100,
                  "cm (now", CAM_FIX * 100, "), heading", theta * 180 / PI, "deg");
}

// The camera sees the marker; the OTV center is MARKER_BACK in front of it and MARKER_LEFT to its right
void readCenter() {
  theta = Enes100.getTheta();
  x = Enes100.getX() + MARKER_BACK * cos(theta) + MARKER_LEFT * sin(theta);
  y = Enes100.getY() + MARKER_BACK * sin(theta) - MARKER_LEFT * cos(theta);
}
