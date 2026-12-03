"""
FOLLOW THE BALL: the camera moves with the hoop, so the hoop just keeps the
ball in the middle of the camera image:
  ball left of centre = move left (A), right = D, above = up (W), below = S,
  inside the white "centred" box = stop. No ball seen = stop.
It sends the same messages as holding W A S D. NO limits: it goes wherever
the ball leads, so keep an eye on it (T = pause, Esc = quit).
  T = pause / resume following     W A S D = move by hand (always wins)
Click the little pygame window so it has focus. Esc or close it to quit.
Tune in config.py: TRACK_DEADZONE (size of the centred box), TRACK_FLIP_X / _Y.

Windows: "ball camera" (RealSense color + ball tracking + target map),
"depth camera" (RealSense depth: near = red, far = blue), "face camera" (laptop).

Setup (once):  pip install pyserial pygame
Arduino:       upload arduino/server/server.ino
Run:           python main.py              (finds the Arduino automatically)
          or:  python main.py COM5
Close the Arduino Serial Monitor first: only one program can use the port.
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
             f"Run again with the port, e.g. python main.py COM5")


def ball_to_keys(bx, by, width, height):
    """Which keys to 'hold' so the hoop moves toward the ball.
    Ball left of centre -> "a", right -> "d", above -> "w", below -> "s"."""
    dx = bx / width - 0.5    # -0.5 (left edge) .. +0.5 (right edge)
    dy = by / height - 0.5   # -0.5 (top) .. +0.5 (bottom)
    if config.TRACK_FLIP_X:
        dx = -dx
    if config.TRACK_FLIP_Y:
        dy = -dy
    keys = ""
    if dx < -config.TRACK_DEADZONE:
        keys += "a"
    elif dx > config.TRACK_DEADZONE:
        keys += "d"
    if dy < -config.TRACK_DEADZONE:
        keys += "w"
    elif dy > config.TRACK_DEADZONE:
        keys += "s"
    return keys


def main():
    port = find_port()
    ser = serial.Serial(port, BAUD, timeout=0)
    print(f"Connected to {port}. Waiting for the Arduino to restart...")
    time.sleep(2)  # opening the port resets the Uno

    # Cameras (same as camera_test.py)
    ball_camera = open_ball_camera()
    same_camera = not config.USE_REALSENSE and config.BALL_CAMERA == config.FACE_CAMERA
    face_camera = ball_camera if same_camera else BackgroundCamera(open_camera(config.FACE_CAMERA))
    realsense = ball_camera if config.USE_REALSENSE else None
    tracker = BallTracker()
    face_detector = FaceDetector()

    pygame.init()
    screen = pygame.display.set_mode((380, 180))
    pygame.display.set_caption("Hoop follows the ball")
    font = pygame.font.SysFont(None, 40)
    small = pygame.font.SysFont(None, 24)
    clock = pygame.time.Clock()

    following = True              # T = pause / resume following
    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                running = False
            elif event.type == pygame.KEYDOWN and event.key == pygame.K_t:
                following = not following
                print("Following the ball:", "ON" if following else "OFF")

        # 1. Find the ball in the camera image
        ok, frame = ball_camera.read()
        ball = detect_ball(frame)[0] if ok else None
        ball_keys = ""
        if ball is not None:
            height, width = frame.shape[:2]
            ball_keys = ball_to_keys(ball[0], ball[1], width, height)

        # 2. Move: real keys win, otherwise the ball "holds" the keys
        pressed = pygame.key.get_pressed()
        held = "".join(name for name, code in KEYS if pressed[code])
        if following and not held:
            held = ball_keys
        ser.write((held + "\n").encode())
        ser.reset_input_buffer()   # ignore what the Arduino prints

        # 3. Camera windows: ball camera (+ centred box), depth camera, face camera
        if ok:
            height, width = frame.shape[:2]
            if realsense is not None:
                position_3d = realsense.ball_position_3d(*ball) if ball is not None else None
                tracker.update(ball, width, height, now=realsense.timestamp,
                               position_3d=position_3d, focal_length=realsense.intrinsics.fx)
                depth_view = realsense.depth_view()
                if ball is not None and tracker.distance() is not None:
                    bx, by, radius = ball
                    cv2.circle(depth_view, (int(bx), int(by)), int(radius), (255, 255, 255), 2)
                    write_text(depth_view, f"Ball: {tracker.distance():.2f} m", 0)
                cv2.imshow("depth camera", depth_view)
            else:
                tracker.update(ball, width, height)
            dz_x, dz_y = int(config.TRACK_DEADZONE * width), int(config.TRACK_DEADZONE * height)
            cv2.rectangle(frame, (width // 2 - dz_x, height // 2 - dz_y),
                          (width // 2 + dz_x, height // 2 + dz_y), (255, 255, 255), 1)
            draw_ball(frame, ball, tracker, tracker.predict_wall_hit())
            cv2.imshow("ball camera", frame)
        ok_face, face_frame = (ok, frame) if same_camera else face_camera.read()
        if ok_face and not same_camera:
            draw_faces(face_frame, face_detector.detect(face_frame))
            cv2.imshow("face camera", face_frame)
        cv2.waitKey(1)  # lets OpenCV draw its windows

        # 4. Pygame window
        screen.fill((20, 20, 20))
        screen.blit(font.render(f"Holding: {held.upper() or '-'}", True, (255, 165, 0)), (20, 30))
        status = "Following ball: " + ("ON" if following else "OFF (press T)")
        if following and ball is None:
            status += "   (no ball seen)"
        screen.blit(small.render(status, True, (0, 200, 0) if following else (180, 180, 180)), (20, 85))
        screen.blit(small.render("W/A/S/D = move by hand   T = follow on/off",
                                 True, (180, 180, 180)), (20, 120))
        screen.blit(small.render("Esc = quit", True, (180, 180, 180)), (20, 145))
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
