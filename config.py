"""All the settings you'll want to tweak, in one place."""

# Cameras (0 = built-in laptop camera).
# Laptop camera -> person identification, USB camera -> ball tracking.
# For now both use the laptop camera. When the USB camera is plugged in,
# set BALL_CAMERA = 1 (try 2 if 1 opens the wrong camera).
FACE_CAMERA = 0
BALL_CAMERA = 0
FRAME_WIDTH = 640

# Ball camera type:
#   True  -> Intel RealSense D435i (color + depth), BALL_CAMERA is ignored
#   False -> normal camera (laptop/USB webcam) at index BALL_CAMERA, for testing
USE_REALSENSE = True
REALSENSE_WIDTH = 640
REALSENSE_HEIGHT = 480
REALSENSE_FPS = 60         # color supports 6/15/30/60 at 640x480
DEPTH_MIN_M = 0.2          # ignore depth readings outside this range (meters)
DEPTH_MAX_M = 8.0
DEPTH_MIN_PIXELS = 5       # need at least this many good depth pixels on the ball,
                           # otherwise fall back to the size-based distance
FRAME_HEIGHT = 480
FPS = 30

# Basketball color range in HSV (H: 0-179, S: 0-255, V: 0-255).
# Find the right values for your ball with:  python calibrate_hsv.py
BALL_HSV_LOW = (80, 128, 50)
BALL_HSV_HIGH = (100, 255, 255)

# Ignore orange blobs smaller than this (pixels), they're just noise
MIN_BALL_RADIUS = 8

# Tracking
MAX_MISSED_FRAMES = 5      # forget the ball after this many frames without it
HISTORY_LENGTH = 15        # how many past positions to remember

# Distance estimation (the camera faces the shooter; the ball flies toward it).
# Distance comes from how big the ball looks on screen.
BALL_RADIUS_M = 0.09       # real ball radius in meters (measure your ball)
FOCAL_LENGTH_PX = 500      # TODO Check this for your camera (depends on lens, zoom, etc).
                           # (Not used with the RealSense: it knows its own focal length.)

# Prediction of where the ball reaches the wall (hoop/camera plane)
MIN_POINTS_FOR_PREDICTION = 5
PREDICTION_POINTS = 8      # fit only the last 8 positions (~0.25 s), so frames from
                           # before the shot (ball held still) drop out quickly
USE_GRAVITY = False         # set False when testing by moving the ball by HAND,
                           # otherwise predictions drop to the bottom of the map
MIN_APPROACH_SPEED = 0.5   # m/s; slower than this = not a shot
MAX_PREDICTION_TIME = 2.0  # s; ignore predictions further in the future

# Face detection
FACE_DETECT_EVERY_N_FRAMES = 5   # faces move slowly, so skip frames to save CPU

# Ball following in main.py (press T to pause). The camera moves with the hoop.
# PID per axis: error = ball offset from centre (-0.5..0.5), output = fraction of full speed.
TRACK_KP = 1.2            # P: bigger = faster toward the ball (too big = overshoot / wobble)
TRACK_KI = 0.0             # I: fixes a steady offset; start at 0, add a little (0.5) if needed
TRACK_KD = 0.15            # D: reacts to the ball's motion + damps overshoot (too big = jittery)
TRACK_DEADZONE = 0.03      # ball within 2% of the centre = no P/I push
TRACK_FLIP_X = True       # True if the hoop goes left when the ball goes right
TRACK_FLIP_Y = True       # True if the hoop goes up when the ball goes down
