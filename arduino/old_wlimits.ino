// Hold-to-move hoop control (AccelStepper)
// Run test.py (or hoop_control.py) on the computer and HOLD keys:
//   a / d -> X motor (horizontal): left / right
//   w / s -> Y motor (vertical):   up / down
// Motors move while a key is held and slow to a stop when it's released.
// CNC Shield V3 stacked on Uno, DRV8825 drivers, no microstep jumpers (full step)
// Library Manager: install "AccelStepper" by Mike McCauley
// Close the Arduino Serial Monitor before running the Python script (only one program can use the port).
//
// Same as stepper_fast.ino, plus (marked ADDED):
//   - "m<dx>,<dy>" line = small move for main.py (dx steps right, dy steps down)
//   - prints "RESET" once at startup, so main.py knows the position is back to 0 0
//   - prints "P <x> <y>" (motor positions in steps) only when both motors have
//     just STOPPED, so printing never delays a step (no stalling)
//   - WORKING RANGE (hard-coded below, main.py can also send "L<xmin>,<xmax>,<ymin>,<ymax>").
//     Once an axis enters its range it can't leave it again: a held key runs
//     to the edge of the range and slows down to stop exactly there.
//     (Positions: steps right / down from the start corner.)

#include <AccelStepper.h>

#define X_STEP 2
#define X_DIR  5
#define Y_STEP 3
#define Y_DIR  6
#define EN_PIN 8

// ---------------- Tuning ----------------
const float MAX_SPEED = 1000;          // steps/sec
const float ACCEL     = 6000;          // steps/sec^2 (higher = snappier start/stop)
const unsigned long TIMEOUT_MS = 250;  // stop if the computer goes quiet (unplugged, script closed)

// Direction fixes: if a key moves the wrong way, flip that axis's sign (1 <-> -1)
const int X_RIGHT = 1;                 // if "d" moves left, change to -1
// Y: W = up = NEGATIVE ticks, S = down = POSITIVE ticks (range 50..1600 = top..bottom).
// If W physically moves DOWN, change Y_INVERT to true (the tick signs stay the same).
const bool Y_INVERT = false;

const long FAR = 1000000L;             // "keep going" target distance while a key is held

AccelStepper stepperX(AccelStepper::DRIVER, X_STEP, X_DIR);
AccelStepper stepperY(AccelStepper::DRIVER, Y_STEP, Y_DIR);

int xDir = 0, yDir = 0;                // -1, 0, +1
unsigned long lastCmd = 0;
char buf[24];                         // ADDED: 24 instead of 8, fits "L-1000,10000,-1000,10000"
byte len = 0;
bool wasMoving = true;                 // ADDED: true so the start position (0 0) gets printed

// ADDED: working range, in steps right (X) / down (Y) from the start
// Hard-coded so the limits work even if the "L" line from main.py is missed
long xMin = 100, xMax = 1600;          // same as X_RANGE in main.py
long yMin = -1600, yMax = -10;         // same as Y_RANGE in main.py
bool xInside = false, yInside = false; // becomes true once that axis enters its range

// ADDED: motor steps * sign = steps right (X) / down (Y)
const int X_SIGN = X_RIGHT;
const int Y_SIGN = 1;                  // Y position = motor ticks (down = +)
long posX() { return stepperX.currentPosition() * X_SIGN; }
long posY() { return stepperY.currentPosition() * Y_SIGN; }

// ADDED: "P <x> <y>" = steps right and down from the start (top-left corner)
void reportPosition() {
  Serial.print("P ");
  Serial.print(posX());
  Serial.print(' ');
  Serial.println(posY());              // top = small, bottom = big (e.g. 50 .. 1600)
}

void setupStepper(AccelStepper &s) {
  s.setMaxSpeed(MAX_SPEED);
  s.setAcceleration(ACCEL);
  s.setMinPulseWidth(3);               // DRV8825 needs >= 1.9 us step pulses
}

// Only touch the stepper when the held direction actually changes
// ADDED: inside / lo / hi / sign: once inside the range, run to its edge instead of FAR
void setDir(AccelStepper &s, int &cur, int newDir, bool inside, long lo, long hi, int sign) {
  if (newDir == cur) return;
  cur = newDir;
  if (newDir == 0) s.stop();                                 // decelerate to a stop
  else if (inside) s.moveTo((newDir * sign > 0 ? hi : lo) * sign);  // ADDED: stop at the edge
  else s.moveTo(s.currentPosition() + (long)newDir * FAR);   // run that way (reverses smoothly)
}

void setDirX(int newDir) { setDir(stepperX, xDir, newDir, xInside, xMin, xMax, X_SIGN); }  // ADDED
void setDirY(int newDir) { setDir(stepperY, yDir, newDir, yInside, yMin, yMax, Y_SIGN); }  // ADDED

// ADDED: "L100,1600,50,1600" = working range X 100..1600, Y 50..1600
void handleLimits() {
  char *p = buf + 1;
  xMin = strtol(p, &p, 10); p++;
  xMax = strtol(p, &p, 10); p++;
  yMin = strtol(p, &p, 10); p++;
  yMax = strtol(p, &p, 10);
}

// ADDED: the first time an axis is inside its range, lock it in. If a key is
// held right then, re-aim that motor at the range edge.
void checkInside() {
  if (!xInside && posX() >= xMin && posX() <= xMax) {
    xInside = true;
    int d = xDir; xDir = 0; setDirX(d);
  }
  if (!yInside && posY() >= yMin && posY() <= yMax) {
    yInside = true;
    int d = yDir; yDir = 0; setDirY(d);
  }
}

// ADDED: "m30,-20" = 30 steps right, 20 steps up (for main.py).
// Added to the target, so every step main.py asks for is made and main.py
// can keep count of the position itself.
void handleNudge() {
  long dx = atol(buf + 1);
  char *comma = strchr(buf, ',');
  long dy = comma ? atol(comma + 1) : 0;
  long x = stepperX.targetPosition() * X_SIGN + dx;   // ADDED: work in steps right / down,
  long y = stepperY.targetPosition() * Y_SIGN + dy;   // so the range can be applied
  if (xInside) x = constrain(x, xMin, xMax);
  if (yInside) y = constrain(y, yMin, yMax);
  if (dx != 0) { xDir = 0; stepperX.moveTo(x * X_SIGN); }
  if (dy != 0) { yDir = 0; stepperY.moveTo(y * Y_SIGN); }
}

// A line like "wd" means W and D are held; an empty line means nothing is held
void handleLine() {
  buf[len] = '\0';
  if (buf[0] == 'm') {                 // ADDED
    handleNudge();
    lastCmd = millis();
    return;
  }
  if (buf[0] == 'L') {                 // ADDED
    handleLimits();
    lastCmd = millis();
    return;
  }
  int nx = 0, ny = 0;
  for (byte i = 0; i < len; i++) {
    switch (buf[i]) {
      case 'a': case 'A': nx -= X_RIGHT; break;
      case 'd': case 'D': nx += X_RIGHT; break;
      case 'w': case 'W': ny -= 1;       break;   // W = up   = negative ticks
      case 's': case 'S': ny += 1;       break;   // S = down = positive ticks
    }
  }
  nx = constrain(nx, -1, 1);           // a + d together cancel out
  ny = constrain(ny, -1, 1);
  setDirX(nx);                         // ADDED: setDirX/Y = setDir + the range
  setDirY(ny);
  lastCmd = millis();
}

void setup() {
  Serial.begin(115200);

  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);           // enable drivers

  setupStepper(stepperX);
  setupStepper(stepperY);
  stepperY.setPinsInverted(Y_INVERT, false, false);  // flips Y motor direction only

  Serial.println("RESET");             // ADDED: once at startup (position is 0 0 again)
}

void loop() {
  // Read held-key lines from the computer
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      handleLine();
      len = 0;
    } else if (c != '\r' && len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }

  // Safety: no message for a while -> stop both motors
  if (millis() - lastCmd > TIMEOUT_MS) {
    setDirX(0);
    setDirY(0);
  }

  checkInside();                       // ADDED: lock each axis into its range once it's in

  // Must be called as often as possible: no delay() in loop
  stepperX.run();
  stepperY.run();

  // ADDED: print the position once, right after both motors stop
  bool moving = stepperX.isRunning() || stepperY.isRunning();
  if (wasMoving && !moving) reportPosition();
  wasMoving = moving;
}
