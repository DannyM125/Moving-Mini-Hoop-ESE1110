// Hold-to-move hoop control (AccelStepper)
// Run test.py (or hoop_control.py) on the computer and HOLD keys:
//   a / d -> X motor (horizontal): left / right
//   w / s -> Y motor (vertical):   up / down
// Motors move while a key is held and slow to a stop when it's released.
//
// Hoop position: START WITH THE HOOP IN THE TOP-LEFT CORNER. That's 0, 0.
// Every 100 ms the Arduino prints "P <x> <y>": steps RIGHT and DOWN from
// the top-left corner.
// To re-zero: put the hoop in the top-left corner and press the Arduino's
// RESET button. It prints "RESET" and the position starts again at 0, 0.
// (Opening the serial port also resets the Arduino.)
//
// main.py also sends small moves: "m<dx>,<dy>" = dx steps right, dy steps down
// (negative = left / up), e.g. "m30,-20".
//
// CNC Shield V3 stacked on Uno, DRV8825 drivers, no microstep jumpers (full step)
// Library Manager: install "AccelStepper" by Mike McCauley
// Close the Arduino Serial Monitor before running the Python script.

#include <AccelStepper.h>

#define X_STEP 2
#define X_DIR  5
#define Y_STEP 3
#define Y_DIR  6
#define EN_PIN 8

// ---------------- Tuning ----------------
const float X_MAX_SPEED = 2500;        // X (horizontal) top speed, steps/sec
const float X_ACCEL     = 6000;        // X (horizontal) acceleration, steps/sec^2
const float Y_MAX_SPEED = 1300;        // Y (vertical) top speed, steps/sec (was 1300: stalled sometimes)
const float Y_ACCEL     = 4500;        // Y (vertical) acceleration, steps/sec^2 (was 4500: stalled sometimes)
const unsigned long TIMEOUT_MS = 250;  // stop if the computer goes quiet
const unsigned long REPORT_MS  = 100;  // how often to print the position

// Direction fixes: if a key moves the wrong way, flip that axis's sign (1 <-> -1)
const int X_RIGHT = 1;                 // if "d" moves left, change to -1
const int Y_DOWN  = -1;                // if "s" moves up, change to 1

const long FAR = 1000000L;             // "keep going" target while a key is held

AccelStepper stepperX(AccelStepper::DRIVER, X_STEP, X_DIR);
AccelStepper stepperY(AccelStepper::DRIVER, Y_STEP, Y_DIR);

// Held direction per axis: X: -1 = left, +1 = right. Y: -1 = up, +1 = down. 0 = stop
int xDir = 0, yDir = 0;
unsigned long lastCmd = 0;
unsigned long lastReport = 0;
char buf[16];
byte len = 0;

void setupStepper(AccelStepper &s, float maxSpeed, float accel) {
  s.setMaxSpeed(maxSpeed);
  s.setAcceleration(accel);
  s.setMinPulseWidth(3);               // DRV8825 needs >= 1.9 us step pulses
}

// Change an axis's held direction (sign converts right/down into motor steps)
void setDir(AccelStepper &s, int &cur, int newDir, int sign) {
  if (newDir == cur) return;
  cur = newDir;
  if (newDir == 0) s.stop();                           // release: smooth slow-down
  else s.moveTo(s.currentPosition() + (long)newDir * sign * FAR);
}

// Small move of some steps (+ = right / down)
void nudge(AccelStepper &s, int &cur, long steps, int sign) {
  if (steps == 0) return;
  cur = 0;                                             // not a held key anymore
  s.moveTo(s.currentPosition() + steps * sign);
}

// "m30,-20" -> 30 steps right, 20 steps up
void handleNudge() {
  buf[len] = '\0';
  long dx = atol(buf + 1);
  char *comma = strchr(buf, ',');
  long dy = comma ? atol(comma + 1) : 0;
  nudge(stepperX, xDir, dx, X_RIGHT);
  nudge(stepperY, yDir, dy, Y_DOWN);
  lastCmd = millis();
}

// "P <x> <y>": steps right and down from the top-left start corner
void reportPosition() {
  Serial.print("P ");
  Serial.print(stepperX.currentPosition() * X_RIGHT);
  Serial.print(' ');
  Serial.println(stepperY.currentPosition() * Y_DOWN);
}

// A line like "wd" means W and D are held; an empty line means nothing is held
void handleLine() {
  if (len > 0 && buf[0] == 'm') {
    handleNudge();
    return;
  }
  int nx = 0, ny = 0;
  for (byte i = 0; i < len; i++) {
    switch (buf[i]) {
      case 'a': case 'A': nx -= 1; break;   // left
      case 'd': case 'D': nx += 1; break;   // right
      case 'w': case 'W': ny -= 1; break;   // up
      case 's': case 'S': ny += 1; break;   // down
    }
  }
  setDir(stepperX, xDir, constrain(nx, -1, 1), X_RIGHT);
  setDir(stepperY, yDir, constrain(ny, -1, 1), Y_DOWN);
  lastCmd = millis();
}

void setup() {
  Serial.begin(115200);

  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);           // enable drivers

  setupStepper(stepperX, X_MAX_SPEED, X_ACCEL);
  setupStepper(stepperY, Y_MAX_SPEED, Y_ACCEL);

  // Runs on every reset (RESET button, power-up, port opened): zero the position
  stepperX.setCurrentPosition(0);
  stepperY.setCurrentPosition(0);
  Serial.println("RESET");
  reportPosition();
}

void loop() {
  // Read lines from the computer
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
    setDir(stepperX, xDir, 0, X_RIGHT);
    setDir(stepperY, yDir, 0, Y_DOWN);
  }

  if (millis() - lastReport >= REPORT_MS) {
    lastReport = millis();
    reportPosition();
  }

  // Must be called as often as possible: no delay() in loop
  stepperX.run();
  stepperY.run();
}
