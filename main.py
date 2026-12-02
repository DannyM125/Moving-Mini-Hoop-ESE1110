"""
Follow the ball: moves the hoop in small steps so the ball ends up in the
middle of the ball camera's picture, without going past the step limits below.

Run:
    python main.py              (finds the Arduino automatically)
    python main.py COM5         (or give the port)

Arduino: upload arduino/server/server.ino, close the Serial Monitor.
START WITH THE HOOP IN THE TOP-LEFT CORNER: that's position 0, 0 (opening the
port resets the Arduino). Position = steps right and down from that corner.

Keys (click the video window first):
    f   start / stop following (starts stopped, for safety)
    q   quit

How it works: FOLLOW_HZ times per second, look at how far the ball is from
the middle of the picture. If it's more than DEADBAND_PX away, move a few
steps toward it (STEPS_PER_PIXEL, at most MAX_STEPS per move). Small, frequent
moves = smooth, gentle following.
"""

import time

import cv2

import config
from ball_tracking import BallTracker, detect_ball
from camera import open_ball_camera
from camera_test import draw_ball, write_text
from hoop_serial import Arduino

# ---------------- Following settings ----------------
FOLLOW_HZ = 10          # adjustments per second
DEADBAND_PX = 40        # ball this close to the middle (pixels): don't move
STEPS_PER_PIXEL = 0.3   # how hard to move toward the ball
MAX_STEPS = 40          # biggest single adjustment, in steps (keeps moves MINOR)

# Hard limits: how far the hoop may go from the top-left corner, in steps.
# Full step = 200 steps per motor turn, so: limit = (travel per turn) x turns,
# e.g. 2 mm belt x 20-tooth pulley = 40 mm/turn -> 5 steps per mm.
# Measure the rig's travel and subtract a little for safety.
X_LIMITS = (0, 3000)    # (left edge, right edge)   steps right of the corner
Y_LIMITS = (0, 2000)    # (top edge, bottom edge)   steps down from the corner

# If the hoop moves AWAY from the ball, flip that axis (+1 <-> -1)
FOLLOW_X = +1           # +1: ball right of middle -> move right
FOLLOW_Y = +1           # +1: ball below middle   -> move down


def steps_toward(error_px):
    """Steps to move for a ball error_px pixels from the middle (0 inside the deadband)."""
    if abs(error_px) < DEADBAND_PX:
        return 0
    steps = error_px * STEPS_PER_PIXEL
    return int(max(-MAX_STEPS, min(MAX_STEPS, steps)))


def keep_inside(position, steps, limits):
    """Shrink a move so position + steps stays inside limits."""
    low, high = limits
    target = max(low, min(high, position + steps))
    return target - position


def follow_ball(ball, frame_width, frame_height, position):
    """The (dx, dy) adjustment toward the ball, in steps (+ = right / down)."""
    x, y, _ = ball
    error_x = x - frame_width / 2      # pixels right of the middle
    error_y = y - frame_height / 2     # pixels below the middle
    dx = FOLLOW_X * steps_toward(error_x)
    dy = FOLLOW_Y * steps_toward(error_y)
    dx = keep_inside(position[0], dx, X_LIMITS)
    dy = keep_inside(position[1], dy, Y_LIMITS)
    return dx, dy


def main():
    print(f"Ball HSV range: low {config.BALL_HSV_LOW}, high {config.BALL_HSV_HIGH}")
    arduino = Arduino()
    ball_camera = open_ball_camera()
    realsense = ball_camera if config.USE_REALSENSE else None
    window = "follow the ball (f = follow on/off, q = quit)"

    tracker = BallTracker()
    following = False
    last_move = 0
    dx = dy = 0

    while True:
        ok, frame = ball_camera.read()
        if not ok:
            continue
        arduino.update()   # notices an Arduino RESET (position back to 0, 0)

        # Ball tracking
        ball, _ = detect_ball(frame)
        height, width = frame.shape[:2]
        if realsense is not None:
            position_3d = realsense.ball_position_3d(*ball) if ball is not None else None
            tracker.update(ball, width, height, now=realsense.timestamp,
                           position_3d=position_3d, focal_length=realsense.intrinsics.fx)
        else:
            tracker.update(ball, width, height)

        # Follow: a small move toward the ball, FOLLOW_HZ times per second,
        # never past X_LIMITS / Y_LIMITS.
        # No position from the Arduino yet = we can't check the limits = don't move.
        if time.time() - last_move >= 1 / FOLLOW_HZ:
            last_move = time.time()
            dx = dy = 0
            if following and ball is not None and arduino.position is not None:
                dx, dy = follow_ball(ball, width, height, arduino.position)
                arduino.nudge(dx, dy)

        # Draw: ball, the middle + deadband box, status
        draw_ball(frame, ball, tracker, None)
        cx, cy = width // 2, height // 2
        cv2.rectangle(frame, (cx - DEADBAND_PX, cy - DEADBAND_PX),
                      (cx + DEADBAND_PX, cy + DEADBAND_PX), (255, 255, 255), 1)
        status = f"FOLLOWING  move {dx:+d}, {dy:+d}" if following else "stopped (press f)"
        write_text(frame, status, 1, (0, 255, 0) if following else (0, 0, 255))
        write_text(frame, arduino.position_text(), 2)
        cv2.imshow(window, frame)

        key = chr(cv2.waitKey(1) & 0xFF).lower()
        if key == "q":
            break
        if key == "f":
            following = not following
            print("Following" if following else "Stopped")

    arduino.close()
    ball_camera.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
