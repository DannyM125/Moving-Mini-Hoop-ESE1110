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
const int Y_UP    = 1;                 // if "w" moves down, change to -1

const long FAR = 1000000L;             // "keep going" target distance while a key is held

AccelStepper stepperX(AccelStepper::DRIVER, X_STEP, X_DIR);
AccelStepper stepperY(AccelStepper::DRIVER, Y_STEP, Y_DIR);

int xDir = 0, yDir = 0;                // -1, 0, +1
unsigned long lastCmd = 0;
char buf[16];                         // ADDED: 16 instead of 8, fits "m-40,-40"
byte len = 0;

void setupStepper(AccelStepper &s) {
  s.setMaxSpeed(MAX_SPEED);
  s.setAcceleration(ACCEL);
  s.setMinPulseWidth(3);               // DRV8825 needs >= 1.9 us step pulses
}

// Only touch the stepper when the held direction actually changes
void setDir(AccelStepper &s, int &cur, int newDir) {
  if (newDir == cur) return;
  cur = newDir;
  if (newDir == 0) s.stop();                                 // decelerate to a stop
  else s.moveTo(s.currentPosition() + (long)newDir * FAR);   // run that way (reverses smoothly)
}

// ADDED: "m30,-20" = 30 steps right, 20 steps up (for main.py).
// Added to the target, so every step main.py asks for is made and main.py
// can keep count of the position itself.
void handleNudge() {
  long dx = atol(buf + 1);
  char *comma = strchr(buf, ',');
  long dy = comma ? atol(comma + 1) : 0;
  if (dx != 0) { xDir = 0; stepperX.moveTo(stepperX.targetPosition() + dx * X_RIGHT); }
  if (dy != 0) { yDir = 0; stepperY.moveTo(stepperY.targetPosition() - dy * Y_UP); }
}

// A line like "wd" means W and D are held; an empty line means nothing is held
void handleLine() {
  buf[len] = '\0';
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
      case 'w': case 'W': ny += Y_UP;    break;
      case 's': case 'S': ny -= Y_UP;    break;
    }
  }
  nx = constrain(nx, -1, 1);           // a + d together cancel out
  ny = constrain(ny, -1, 1);
  setDir(stepperX, xDir, nx);
  setDir(stepperY, yDir, ny);
  lastCmd = millis();
}

void setup() {
  Serial.begin(115200);

  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);           // enable drivers

  setupStepper(stepperX);
  setupStepper(stepperY);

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
    setDir(stepperX, xDir, 0);
    setDir(stepperY, yDir, 0);
  }

  // Must be called as often as possible: no delay() in loop
  stepperX.run();
  stepperY.run();
}
