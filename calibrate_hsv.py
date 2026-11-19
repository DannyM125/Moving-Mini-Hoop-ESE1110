"""
HSV calibration tool: finds the color range of your basketball.

Run:
    python3 calibrate_hsv.py

The window shows the ball camera's image (the RealSense color image if
USE_REALSENSE is on in config.py) with every pixel OUTSIDE the color
range blacked out. Drag the sliders until only the ball is left, then press q.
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

What you see here is exactly what main.py's tracker sees, because both use
make_ball_mask() from ball_tracking.py.
"""

import cv2

import config
from ball_tracking import make_ball_mask
from camera import open_ball_camera

WINDOW = "HSV calibration (press q to quit)"


def create_sliders():
    """Add the 4 sliders to the window, starting at the values in config.py."""
    low, high = config.BALL_HSV_LOW, config.BALL_HSV_HIGH

    def do_nothing(value):
        pass  # OpenCV requires a callback; we read the sliders each frame instead

    # createTrackbar(name, window, starting value, max value, callback)
    cv2.createTrackbar("H low", WINDOW, low[0], 179, do_nothing)   # hue goes 0-179
    cv2.createTrackbar("H high", WINDOW, high[0], 179, do_nothing)
    cv2.createTrackbar("S low", WINDOW, low[1], 255, do_nothing)
    cv2.createTrackbar("V low", WINDOW, low[2], 255, do_nothing)


def read_sliders():
    """Return the current (low, high) HSV range from the sliders."""
    h_low = cv2.getTrackbarPos("H low", WINDOW)
    h_high = cv2.getTrackbarPos("H high", WINDOW)
    s_low = cv2.getTrackbarPos("S low", WINDOW)
    v_low = cv2.getTrackbarPos("V low", WINDOW)

    low = (h_low, s_low, v_low)
    high = (h_high, 255, 255)
    return low, high


def main():
    camera = open_ball_camera()  # RealSense or webcam, depending on USE_REALSENSE

    cv2.namedWindow(WINDOW)
    create_sliders()
    low, high = read_sliders()

    while True:
        ok, frame = camera.read()
        if not ok:
            print("Could not read a frame from the camera.")
            break

        low, high = read_sliders()
        mask = make_ball_mask(frame, low, high)

        # Keep the camera image only where the mask is white
        only_ball = cv2.bitwise_and(frame, frame, mask=mask)
        cv2.imshow(WINDOW, only_ball)

        # Wait 30 ms for a key press. This pause also lets the sliders respond.
        if cv2.waitKey(30) & 0xFF == ord("q"):
            break

    camera.release()
    cv2.destroyAllWindows()

    print("\nPaste these lines into config.py:")
    print(f"BALL_HSV_LOW = {low}")
    print(f"BALL_HSV_HIGH = {high}")


if __name__ == "__main__":
    main()
