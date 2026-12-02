"""
HSV calibration tool: finds the color range of your basketball.

Run:
    python calibrate_hsv.py

Uses the ball camera: the RealSense if USE_REALSENSE is on in config.py,
otherwise camera BALL_CAMERA. Windows:

    "color"      The normal camera image. Green circle = the ball the tracker
                 would find with the current slider values. Move the mouse over
                 the ball to see that pixel's HSV values (and its depth).
    "HSV mask"   Same image with every pixel OUTSIDE the color range blacked
                 out. The sliders are on this window.
    "depth"      (RealSense only) Distance image: near = red, far = blue,
                 no reading = black. Shows the ball's distance in meters.

Drag the sliders until only the ball is left in "HSV mask", then press q.
The values to paste into config.py are printed in the terminal.

What the 4 sliders do (HSV = Hue, Saturation, Value):
    H low / H high  Which colors (hues) to keep. Orange is about 5-20.
                    H low must be smaller than H high.
    S low           Minimum saturation, i.e. how vivid the color must be.
                    Raise it to remove dull colors like skin, wood and walls.
    V low           Minimum brightness. Lower it if the shadowed side of the
                    ball disappears.

S high and V high are always 255 (the maximum): we never want to throw away
pixels for being too vivid or too bright.

What you see here is exactly what camera_test.py's tracker sees, because both use
detect_ball() from ball_tracking.py.
"""

import cv2

import config
from ball_tracking import detect_ball
from camera import open_ball_camera

COLOR_WINDOW = "color"
MASK_WINDOW = "HSV mask"
DEPTH_WINDOW = "depth"

GREEN = (0, 255, 0)
WHITE = (255, 255, 255)

mouse = {"x": None, "y": None}   # where the mouse is over the color/depth window


def remember_mouse(event, x, y, flags, param):
    mouse["x"], mouse["y"] = x, y


def write_text(frame, text, line_number, color=WHITE):
    """Write a line of text in the top-left corner (line 0, 1, 2, ...)."""
    position = (10, 25 + 25 * line_number)
    cv2.putText(frame, text, position, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)  # outline
    cv2.putText(frame, text, position, cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)


def create_sliders():
    """Add the 4 sliders to the mask window, starting at the values in config.py."""
    low, high = config.BALL_HSV_LOW, config.BALL_HSV_HIGH

    def do_nothing(value):
        pass  # OpenCV requires a callback; we read the sliders each frame instead

    # createTrackbar(name, window, starting value, max value, callback)
    cv2.createTrackbar("H low", MASK_WINDOW, low[0], 179, do_nothing)   # hue goes 0-179
    cv2.createTrackbar("H high", MASK_WINDOW, high[0], 179, do_nothing)
    cv2.createTrackbar("S low", MASK_WINDOW, low[1], 255, do_nothing)
    cv2.createTrackbar("V low", MASK_WINDOW, low[2], 255, do_nothing)


def read_sliders():
    """Return the current (low, high) HSV range from the sliders."""
    h_low = cv2.getTrackbarPos("H low", MASK_WINDOW)
    h_high = cv2.getTrackbarPos("H high", MASK_WINDOW)
    s_low = cv2.getTrackbarPos("S low", MASK_WINDOW)
    v_low = cv2.getTrackbarPos("V low", MASK_WINDOW)

    low = (h_low, s_low, v_low)
    high = (h_high, 255, 255)
    return low, high


def main():
    camera = open_ball_camera()  # RealSense or webcam, depending on USE_REALSENSE
    realsense = camera if config.USE_REALSENSE else None

    cv2.namedWindow(COLOR_WINDOW)
    cv2.namedWindow(MASK_WINDOW)
    cv2.setMouseCallback(COLOR_WINDOW, remember_mouse)
    if realsense is not None:
        cv2.namedWindow(DEPTH_WINDOW)
        cv2.setMouseCallback(DEPTH_WINDOW, remember_mouse)
    create_sliders()
    low, high = read_sliders()

    while True:
        ok, frame = camera.read()
        if not ok:
            print("Could not read a frame from the camera, retrying...")
            continue

        low, high = read_sliders()
        ball, mask = detect_ball(frame, low, high)

        # Keep the camera image only where the mask is white
        only_ball = cv2.bitwise_and(frame, frame, mask=mask)
        depth_view = realsense.depth_view() if realsense is not None else None

        # HSV of the pixel under the mouse (read before drawing on the frame)
        hsv_text = None
        if mouse["x"] is not None:
            h, w = frame.shape[:2]
            mx, my = min(mouse["x"], w - 1), min(mouse["y"], h - 1)
            hue, sat, val = cv2.cvtColor(frame[my:my + 1, mx:mx + 1], cv2.COLOR_BGR2HSV)[0, 0]
            hsv_text = f"Mouse: H {hue}  S {sat}  V {val}"
            if realsense is not None:
                d = realsense.depth_at(mx, my)
                hsv_text += f"  depth {d:.2f} m" if d else "  depth: none"

        # Ball found with the current sliders: circle it on every view
        if ball is None:
            write_text(frame, "Ball: not found", 0)
        else:
            x, y, radius = ball
            text = f"Ball: radius {radius:.0f}px"
            if realsense is not None:
                position = realsense.ball_position_3d(x, y, radius)
                text += f", {position[2]:.2f} m away (depth)" if position else ", no depth on ball"
            write_text(frame, text, 0, GREEN)
            for view in (frame, only_ball, depth_view):
                if view is not None:
                    cv2.circle(view, (int(x), int(y)), int(radius), GREEN, 2)
                    cv2.circle(view, (int(x), int(y)), 4, GREEN, -1)
        if hsv_text:
            write_text(frame, hsv_text, 1)
        write_text(only_ball, f"low {low}  high {high}", 0)

        cv2.imshow(COLOR_WINDOW, frame)
        cv2.imshow(MASK_WINDOW, only_ball)
        if depth_view is not None:
            cv2.imshow(DEPTH_WINDOW, depth_view)

        # Wait for a key press. This pause also lets the sliders respond.
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    camera.release()
    cv2.destroyAllWindows()

    print("\nPaste these lines into config.py:")
    print(f"BALL_HSV_LOW = {low}")
    print(f"BALL_HSV_HIGH = {high}")


if __name__ == "__main__":
    main()
