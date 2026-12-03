"""
Same as test2.py (hold W A S D to move the hoop + camera windows + motor
positions), plus a hard-coded WORKING RANGE (X_RANGE / Y_RANGE below):
start at 0, 0; once an axis enters its range, it can't move out of it again.
The range is sent to the Arduino, which stops the motor exactly at the edge
(it knows its real position and plans the slow-down to end there).
  - "depth camera" window: RealSense depth view (near = red, far = blue)
  - X / Y motor position (steps) in the pygame window
  W / S = up / down (Y motor)     A / D = left / right (X motor)
Click the little pygame window so it has focus, then hold keys. Esc or close it to quit.

Setup (once):  pip install pyserial pygame
Arduino:       upload arduino/server/server.ino
Run:           python test3_limits.py              (finds the Arduino automatically)
          or:  python test3_limits.py COM5
Close the Arduino Serial Monitor first: only one program can use the port.

Motor position: steps from where the hoop was when the Arduino started (put it
in the top-left corner first; RESET on the Arduino = back to 0). x = steps right,
y = steps down. While a key is held the numbers are counted live; when the hoop
stops, the Arduino sends its exact count ("P x y") and the numbers snap to it.
"""

import sys
import time

import cv2
import pygame
import serial
from serial.tools import list_ports

import config
from ball_tracking import BallTracker, detect_ball
from camera import BackgroundCamera, open_ball_camera, open_camera
from camera_test import draw_ball, draw_faces, write_text
from facial_detection import FaceDetector

BAUD = 115200
SEND_HZ = 30  # messages per second; the Arduino stops if it hears nothing for 250 ms

# Must match server.ino: used to count the position live while a key is held
MAX_SPEED = 1000   # steps/sec
ACCEL = 6000       # steps/sec^2

# Working range in steps (x = right, y = down from the top-left start corner)
X_RANGE = (100, 1600)
Y_RANGE = (-1600, -10)   # W = up = negative, S = down = positive

KEYS = (("w", pygame.K_w), ("a", pygame.K_a), ("s", pygame.K_s), ("d", pygame.K_d))
HINTS = ("usbmodem", "usbserial", "usb serial", "arduino", "ch340", "wchusb", "ttyacm", "ttyusb")
ARDUINO_VENDOR_IDS = (0x2341, 0x2A03, 0x1A86)  # Arduino, Arduino.org, CH340 clones


def find_port():
    if len(sys.argv) > 1:
        return sys.argv[1]
    ports = list(list_ports.comports())
    for p in ports:
        info = f"{p.device} {p.description}".lower()
        if p.vid in ARDUINO_VENDOR_IDS or any(h in info for h in HINTS):
            return p.device
    names = [p.device for p in ports]
    sys.exit(f"Couldn't find the Arduino. Ports seen: {names}\n"
             f"Run again with the port, e.g. python test3_limits.py COM5")


class MotorPosition:
    """One motor's position in steps: counted live while moving, exact when stopped."""

    def __init__(self):
        self.steps = 0.0
        self.speed = 0.0   # steps/sec, speeds up / slows down like AccelStepper

    def count(self, direction, dt):
        """direction = -1, 0 or +1 (from the keys held), dt = seconds since last time."""
        target = direction * MAX_SPEED
        change = ACCEL * dt
        if self.speed < target:
            self.speed = min(target, self.speed + change)
        elif self.speed > target:
            self.speed = max(target, self.speed - change)
        self.steps += self.speed * dt

    def set_exact(self, steps):
        self.steps, self.speed = float(steps), 0.0

    def keep_inside(self, value_range):
        """At the range edge: stop counting (the Arduino stops the motor there)."""
        low, high = value_range
        if not low <= self.steps <= high:
            self.steps, self.speed = float(max(low, min(high, self.steps))), 0.0


def send_range(ser):
    """Tell the Arduino the working range: "L<xmin>,<xmax>,<ymin>,<ymax>"."""
    ser.write(f"L{X_RANGE[0]},{X_RANGE[1]},{Y_RANGE[0]},{Y_RANGE[1]}\n".encode())


def in_range(steps, value_range):
    return value_range[0] <= steps <= value_range[1]


def keep_keys_inside(held, x_motor, y_motor, x_locked, y_locked):
    """Once an axis is locked in its range, don't send a key that would carry it
    past an edge (looks ahead by the distance the motor needs to slow down)."""
    for locked, motor, (low, high), key_low, key_high in (
            (x_locked, x_motor, X_RANGE, "a", "d"),
            (y_locked, y_motor, Y_RANGE, "w", "s")):   # W = up = -, S = down = +
        if not locked:
            continue
        ahead = motor.steps + motor.speed * abs(motor.speed) / (2 * ACCEL)
        if ahead >= high:
            held = held.replace(key_high, "")
        if ahead <= low:
            held = held.replace(key_low, "")
    return held


def read_arduino(ser, received, x_motor, y_motor):
    """Read "P <x> <y>" (exact position, sent when the hoop stops) and "RESET" (= 0, 0)."""
    received += ser.read(ser.in_waiting).decode(errors="ignore")
    *lines, received = received.split("\n")
    for line in lines:
        parts = line.split()
        if line.strip().endswith("RESET"):
            x_motor.set_exact(0)
            y_motor.set_exact(0)
            send_range(ser)  # a reset clears the Arduino's range: send it again
        elif len(parts) == 3 and parts[0] == "P":
            try:
                x, y = int(parts[1]), int(parts[2])
            except ValueError:
                continue  # garbled line (e.g. right after a reset)
            x_motor.set_exact(x)
            y_motor.set_exact(y)
            print(f"X Motor pos: {x}   Y Motor pos: {y}")
    return received


def main():
    port = find_port()
    ser = serial.Serial(port, BAUD, timeout=0)
    print(f"Connected to {port}. Waiting for the Arduino to restart...")
    time.sleep(2)  # opening the port resets the Uno
    send_range(ser)
    print(f"Working range: X {X_RANGE[0]} to {X_RANGE[1]},  Y {Y_RANGE[0]} to {Y_RANGE[1]}")

    # Cameras (same as camera_test.py)
    ball_camera = open_ball_camera()
    same_camera = not config.USE_REALSENSE and config.BALL_CAMERA == config.FACE_CAMERA
    face_camera = ball_camera if same_camera else BackgroundCamera(open_camera(config.FACE_CAMERA))
    realsense = ball_camera if config.USE_REALSENSE else None
    tracker = BallTracker()
    face_detector = FaceDetector()

    pygame.init()
    screen = pygame.display.set_mode((380, 240))
    pygame.display.set_caption("Hoop control - hold W A S D")
    font = pygame.font.SysFont(None, 40)
    small = pygame.font.SysFont(None, 24)
    clock = pygame.time.Clock()

    x_motor, y_motor = MotorPosition(), MotorPosition()
    x_locked = y_locked = False   # True once that axis has entered its range (display only;
                                  # the Arduino does the actual limiting)
    received = ""
    last_time = time.time()
    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                running = False

        # Motors (same as hoop_control.py)
        pressed = pygame.key.get_pressed()
        held = "".join(name for name, code in KEYS if pressed[code])
        held = keep_keys_inside(held, x_motor, y_motor, x_locked, y_locked)  # stop at the edges
        ser.write((held + "\n").encode())

        # Motor position: counted live from the keys, exact when the Arduino reports a stop
        now = time.time()
        dt, last_time = now - last_time, now
        x_motor.count(("d" in held) - ("a" in held), dt)
        y_motor.count(("s" in held) - ("w" in held), dt)   # S = down = +, W = up = -
        received = read_arduino(ser, received, x_motor, y_motor)
        if x_motor.steps == 0 and y_motor.steps == 0:
            x_locked = y_locked = False   # back at the start (e.g. after RESET)
        x_locked = x_locked or in_range(x_motor.steps, X_RANGE)
        y_locked = y_locked or in_range(y_motor.steps, Y_RANGE)
        if x_locked:
            x_motor.keep_inside(X_RANGE)   # the Arduino stops at the edge, so the count does too
        if y_locked:
            y_motor.keep_inside(Y_RANGE)

        # Cameras: ball tracking + faces (same as camera_test.py).
        # BackgroundCamera never waits; the RealSense waits at most for its next frame.
        ok, ball_frame = ball_camera.read()
        ok_face, face_frame = (ok, ball_frame) if same_camera else face_camera.read()
        if ok:
            ball, _ = detect_ball(ball_frame)
            height, width = ball_frame.shape[:2]
            if realsense is not None:
                position_3d = realsense.ball_position_3d(*ball) if ball is not None else None
                tracker.update(ball, width, height, now=realsense.timestamp,
                               position_3d=position_3d, focal_length=realsense.intrinsics.fx)
                # 3rd camera window: depth view (same pixels as the color image)
                depth_view = realsense.depth_view()
                if ball is not None and tracker.distance() is not None:
                    bx, by, radius = ball
                    cv2.circle(depth_view, (int(bx), int(by)), int(radius), (255, 255, 255), 2)
                    write_text(depth_view, f"Ball: {tracker.distance():.2f} m", 0)
                cv2.imshow("depth camera", depth_view)
            else:
                tracker.update(ball, width, height)
            draw_ball(ball_frame, ball, tracker, tracker.predict_wall_hit())
            cv2.imshow("ball camera", ball_frame)
        if ok_face and not same_camera:
            draw_faces(face_frame, face_detector.detect(face_frame))
            cv2.imshow("face camera", face_frame)
        cv2.waitKey(1)  # lets OpenCV draw its windows

        # Pygame window (same as hoop_control.py) + motor positions
        screen.fill((20, 20, 20))
        screen.blit(font.render(f"Holding: {held.upper() or '-'}", True, (255, 165, 0)), (20, 30))
        screen.blit(font.render(f"X Motor pos: {x_motor.steps:.0f}", True, (255, 255, 255)), (20, 75))
        screen.blit(font.render(f"Y Motor pos: {y_motor.steps:.0f}", True, (255, 255, 255)), (20, 115))
        x_note = "locked in" if x_locked else "not reached yet"
        y_note = "locked in" if y_locked else "not reached yet"
        screen.blit(small.render(f"X range {X_RANGE[0]}-{X_RANGE[1]}: {x_note}",
                                 True, (180, 180, 180)), (20, 160))
        screen.blit(small.render(f"Y range {Y_RANGE[0]}-{Y_RANGE[1]}: {y_note}",
                                 True, (180, 180, 180)), (20, 182))
        screen.blit(small.render("W/S = up/down   A/D = left/right   Esc = quit",
                                 True, (180, 180, 180)), (20, 212))
        pygame.display.flip()
        clock.tick(SEND_HZ)

    ser.write(b"\n")  # release everything before closing
    ser.close()
    pygame.quit()
    ball_camera.release()
    if not same_camera:
        face_camera.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
