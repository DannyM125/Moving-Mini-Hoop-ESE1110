"""
Basketball detection and tracking, for a camera that faces the shooter
(the ball flies TOWARD the camera).

detect_ball(frame)      -> finds the biggest blob in the HSV color range
ball_position_3d(...)   -> turns pixel position + size into meters
BallTracker             -> remembers recent positions and predicts where the
                           ball will reach the wall (the hoop/camera plane)

Coordinates in meters, relative to the camera:
    X = right (+) / left (-)
    Y = up (+) / down (-)
    Z = distance straight out from the camera
"""

import time
from collections import deque
from dataclasses import dataclass

import cv2
import numpy as np

import config

GRAVITY = 9.81  # m/s^2


def make_ball_mask(frame, hsv_low, hsv_high):
    """
    Black-and-white image: white where the color is inside the HSV range.
    Used by both detect_ball() and calibrate_hsv.py, so calibration shows
    exactly what the tracker sees.
    """
    # 1. Blur to reduce noise, then convert to HSV (hue = color)
    blurred = cv2.GaussianBlur(frame, (5, 5), 0)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

    # 2. Keep only pixels in the color range, then clean up specks
    mask = cv2.inRange(hsv, hsv_low, hsv_high)
    mask = cv2.erode(mask, None, iterations=2)
    mask = cv2.dilate(mask, None, iterations=2)
    return mask


def detect_ball(frame, hsv_low=None, hsv_high=None):
    """
    Return ((x, y, radius) in pixels or None, mask).
    Uses the HSV range from config.py unless another one is given
    (calibrate_hsv.py passes the slider values).
    """
    if hsv_low is None:
        hsv_low, hsv_high = config.BALL_HSV_LOW, config.BALL_HSV_HIGH
    mask = make_ball_mask(frame, hsv_low, hsv_high)

    # 3. Find the outlines of the blobs and take the biggest one
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None, mask
    biggest = max(contours, key=cv2.contourArea)

    # 4. Circle around it, and its center from image moments
    (_, _), radius = cv2.minEnclosingCircle(biggest)
    m = cv2.moments(biggest)
    if radius < config.MIN_BALL_RADIUS or m["m00"] == 0:
        return None, mask  # too small: probably noise, not the ball
    x, y = m["m10"] / m["m00"], m["m01"] / m["m00"]
    return (x, y, radius), mask


def ball_position_3d(x, y, radius, frame_width, frame_height, focal_length=None):
    """
    Convert the ball's pixel position and size to meters (X, Y, Z).

    Pinhole camera model: a ball of real radius R at distance Z appears
    (focal_length * R / Z) pixels in radius, so
        Z = focal_length * R / radius_in_pixels
    Its offset from the image center, scaled by Z / focal_length, gives X and Y.
    """
    f = focal_length or config.FOCAL_LENGTH_PX
    Z = f * config.BALL_RADIUS_M / radius
    X = (x - frame_width / 2) * Z / f
    Y = -(y - frame_height / 2) * Z / f   # image y points down, we want up
    return X, Y, Z


@dataclass
class WallHit:
    x: float              # meters right of the camera where the ball arrives
    y: float              # meters above the camera where the ball arrives
    time_left: float      # seconds until it gets there
    approach_speed: float # m/s toward the camera


class BallTracker:
    def __init__(self):
        # Each entry: (time, X, Y, Z) in seconds and meters
        self.history = deque(maxlen=config.HISTORY_LENGTH)
        # Pixel positions, only for drawing the trail
        self.trail = deque(maxlen=config.HISTORY_LENGTH)
        self.missed = 0
        self.used_depth = False  # was the latest position measured by the depth camera?

    def update(self, ball, frame_width, frame_height, now=None, position_3d=None,
               focal_length=None):
        """
        Call once per frame with the result of detect_ball().
        position_3d: (X, Y, Z) from the depth camera, if available. Without it
        the position is estimated from the ball's size on screen, using
        focal_length (pixels) if given, otherwise FOCAL_LENGTH_PX from config.py.
        """
        if ball is None:
            self.missed += 1
            if self.missed > config.MAX_MISSED_FRAMES:
                self.history.clear()  # ball is gone, start fresh next time
                self.trail.clear()
            return

        self.missed = 0
        x, y, radius = ball
        self.used_depth = position_3d is not None
        if position_3d is None:
            position_3d = ball_position_3d(x, y, radius, frame_width, frame_height,
                                           focal_length)
        X, Y, Z = position_3d
        self.history.append((now if now is not None else time.time(), X, Y, Z))
        self.trail.append((int(x), int(y)))

    def distance(self):
        """Latest distance from the camera in meters, or None."""
        return self.history[-1][3] if self.history else None

    def predict_wall_hit(self):
        """
        Predict where the ball will reach the wall (Z = 0), or None.

        Fit the recent 3D points with simple projectile motion:
            X(t) = straight line         (nothing pushes it sideways)
            Z(t) = straight line         (constant speed toward the camera)
            Y(t) = straight line - g*t^2/2   (gravity pulls it down)
        then solve Z(t) = 0.

        Only the most recent PREDICTION_POINTS positions are used, so
        positions from before the shot (ball held still) don't slow it down.
        """
        if len(self.history) < config.MIN_POINTS_FOR_PREDICTION:
            return None

        recent = list(self.history)[-config.PREDICTION_POINTS:]
        t, X, Y, Z = np.array(recent).T
        t = t - t[-1]  # time relative to now (past is negative)
        g = GRAVITY if config.USE_GRAVITY else 0.0

        x_line = np.polyfit(t, X, 1)                      # [speed, position now]
        z_line = np.polyfit(t, Z, 1)
        y_line = np.polyfit(t, Y + 0.5 * g * t ** 2, 1)  # gravity removed

        z_speed, z_now = z_line
        if z_speed > -config.MIN_APPROACH_SPEED:
            return None  # not coming toward the camera

        time_left = -z_now / z_speed   # when Z(t) = z_now + z_speed * t = 0
        if time_left > config.MAX_PREDICTION_TIME:
            return None

        hit_x = np.polyval(x_line, time_left)
        hit_y = np.polyval(y_line, time_left) - 0.5 * g * time_left ** 2
        return WallHit(float(hit_x), float(hit_y), float(time_left), float(-z_speed))
