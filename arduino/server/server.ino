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
//   - "T<x>,<y>" line = go to x, y at TRACK_SPEED (slow). Holding a key takes over.
//   - NO working range / limits: the motors go wherever the keys send them.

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
const float TRACK_SPEED = 400;         // ADDED: steps/sec when following the ball (slow for now)

// Direction fixes: if a key moves the wrong way, flip that axis's sign (1 <-> -1)
const int X_RIGHT = 1;                 // if "d" moves left, change to -1
// Y: W = up = NEGATIVE ticks, S = down = POSITIVE ticks.
// If W physically moves DOWN, change Y_INVERT to true (the tick signs stay the same).
const bool Y_INVERT = false;

const long FAR = 1000000L;             // "keep going" target distance while a key is held

AccelStepper stepperX(AccelStepper::DRIVER, X_STEP, X_DIR);
AccelStepper stepperY(AccelStepper::DRIVER, Y_STEP, Y_DIR);

int xDir = 0, yDir = 0;                // -1, 0, +1
unsigned long lastCmd = 0;
char buf[24];                          // ADDED: 24 instead of 8, fits "T-10000,-10000"
byte len = 0;
bool wasMoving = true;                 // ADDED: true so the start position (0 0) gets printed
bool tracking = false;                 // ADDED: true while moving to a ball target ("T" line)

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
  Serial.println(posY());              // W = up = negative, S = down = positive
}

void setupStepper(AccelStepper &s) {
  s.setMaxSpeed(MAX_SPEED);
  s.setAcceleration(ACCEL);
  s.setMinPulseWidth(3);               // DRV8825 needs >= 1.9 us step pulses
}

// Only touch the stepper when the held direction actually changes
void setDir(AccelStepper &s, int &cur, int newDir) {
  if (newDir == cur) return;
  cur = newDir;
  s.setMaxSpeed(MAX_SPEED);                                  // ADDED: keys = full speed
  if (newDir == 0) s.stop();                                // decelerate to a stop
  else s.moveTo(s.currentPosition() + (long)newDir * FAR);   // run that way (reverses smoothly)
}

void setDirX(int newDir) { setDir(stepperX, xDir, newDir); }
void setDirY(int newDir) { setDir(stepperY, yDir, newDir); }

// ADDED: "m30,-20" = 30 steps right, 20 steps up (for main.py).
// Added to the target, so every step main.py asks for is made and main.py
// can keep count of the position itself.
void handleNudge() {
  long dx = atol(buf + 1);
  char *comma = strchr(buf, ',');
  long dy = comma ? atol(comma + 1) : 0;
  long x = stepperX.targetPosition() * X_SIGN + dx;
  long y = stepperY.targetPosition() * Y_SIGN + dy;
  if (dx != 0) { xDir = 0; stepperX.moveTo(x * X_SIGN); }
  if (dy != 0) { yDir = 0; stepperY.moveTo(y * Y_SIGN); }
}

// ADDED: "T800,-900" = go to x, y slowly
void handleTarget() {
  char *p = buf + 1;
  long x = strtol(p, &p, 10); p++;
  long y = strtol(p, &p, 10);
  xDir = 0; yDir = 0;
  stepperX.setMaxSpeed(TRACK_SPEED);
  stepperY.setMaxSpeed(TRACK_SPEED);
  stepperX.moveTo(x * X_SIGN);
  stepperY.moveTo(y * Y_SIGN);
  tracking = true;
  Serial.print("T ");                  // ADDED: reply, so main.py knows the target arrived
  Serial.print(x);
  Serial.print(' ');
  Serial.println(y);
}

// A line like "wd" means W and D are held; an empty line means nothing is held
void handleLine() {
  buf[len] = '\0';
  if (buf[0] == 'T') {                 // ADDED
    handleTarget();
    lastCmd = millis();
    return;
  }
  if (buf[0] == 'm') {                 // ADDED
    handleNudge();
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
  setDirX(nx);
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
    if (tracking) {                    // ADDED: also stop a ball-following move
      stepperX.stop();
      stepperY.stop();
      tracking = false;
    }
  }

  // Must be called as often as possible: no delay() in loop
  stepperX.run();
  stepperY.run();

  // ADDED: print the position once, right after both motors stop
  bool moving = stepperX.isRunning() || stepperY.isRunning();
  if (wasMoving && !moving) reportPosition();
  wasMoving = moving;
}
