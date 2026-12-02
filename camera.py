"""Opens the cameras with the settings from config.py."""

import threading

import cv2

import config

# Hide OpenCV's "can't grab frame" warning spam (real failures still raise errors)
cv2.utils.logging.setLogLevel(cv2.utils.logging.LOG_LEVEL_ERROR)


def open_camera(index):
    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open camera {index}")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, config.FRAME_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config.FRAME_HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, config.FPS)
    for _ in range(20):   # cameras sometimes need a few tries to start
        if cap.read()[0]:
            return cap
    cap.release()
    raise RuntimeError(f"Camera {index} opened but gives no picture. Is it the RealSense, "
                       "or in use by another app? Run find_cameras.py and set FACE_CAMERA "
                       "in config.py.")


def open_ball_camera():
    """The RealSense if USE_REALSENSE is on, otherwise camera BALL_CAMERA."""
    if config.USE_REALSENSE:
        from realsense_camera import RealSenseCamera  # only needs pyrealsense2 when used
        return RealSenseCamera()
    return open_camera(config.BALL_CAMERA)


class BackgroundCamera:
    """
    Reads a camera in a background thread and keeps only the newest frame.
    read() never waits, so a slow camera (the 30 fps laptop camera) doesn't
    slow down the main loop that's tracking the ball at 60+ fps.
    """

    def __init__(self, camera):
        self.camera = camera
        self.frame = None
        self.running = True
        self.lock = threading.Lock()
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        while self.running:
            ok, frame = self.camera.read()
            if ok:
                with self.lock:
                    self.frame = frame

    def read(self):
        with self.lock:
            if self.frame is None:
                return False, None
            return True, self.frame.copy()

    def release(self):
        self.running = False
        self.thread.join(timeout=1)
        self.camera.release()
