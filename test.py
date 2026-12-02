"""
Hold W A S D to move the hoop (same as hoop_control.py) + the camera views
from camera_test.py (ball tracking on the RealSense, faces on the laptop camera).
  W / S = up / down (Y motor)     A / D = left / right (X motor)
Click the little pygame window so it has focus, then hold keys. Esc or close it to quit.

Setup (once):  pip install pyserial pygame
Arduino:       upload arduino/server/server.ino
Run:           python test.py              (finds the Arduino automatically)
          or:  python test.py COM5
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
from camera_test import draw_ball, draw_faces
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
             f"Run again with the port, e.g. python test.py COM5")


def main():
    port = find_port()
    ser = serial.Serial(port, BAUD, timeout=0)
    print(f"Connected to {port}. Waiting for the Arduino to restart...")
    time.sleep(2)  # opening the port resets the Uno
    ser.reset_input_buffer()

    # Cameras (same as camera_test.py)
    ball_camera = open_ball_camera()
    same_camera = not config.USE_REALSENSE and config.BALL_CAMERA == config.FACE_CAMERA
    face_camera = ball_camera if same_camera else BackgroundCamera(open_camera(config.FACE_CAMERA))
    realsense = ball_camera if config.USE_REALSENSE else None
    tracker = BallTracker()
    face_detector = FaceDetector()

    pygame.init()
    screen = pygame.display.set_mode((380, 200))
    pygame.display.set_caption("Hoop control - hold W A S D")
    font = pygame.font.SysFont(None, 40)
    small = pygame.font.SysFont(None, 24)
    clock = pygame.time.Clock()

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
        ser.write((held + "\n").encode())
        ser.reset_input_buffer()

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
            else:
                tracker.update(ball, width, height)
            draw_ball(ball_frame, ball, tracker, tracker.predict_wall_hit())
            cv2.imshow("ball camera", ball_frame)
        if ok_face and not same_camera:
            draw_faces(face_frame, face_detector.detect(face_frame))
            cv2.imshow("face camera", face_frame)
        cv2.waitKey(1)  # lets OpenCV draw its windows

        # Pygame window (same as hoop_control.py)
        screen.fill((20, 20, 20))
        screen.blit(font.render(f"Holding: {held.upper() or '-'}", True, (255, 165, 0)), (20, 70))
        screen.blit(small.render("W/S = up/down   A/D = left/right   Esc = quit",
                                 True, (180, 180, 180)), (20, 150))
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
