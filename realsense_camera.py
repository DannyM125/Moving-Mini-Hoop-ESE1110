"""
Intel RealSense D435i as the ball camera: color video + depth at the same time.

The color image goes to the same HSV ball detector as the laptop camera.
The depth image is aligned to the color image, so the depth of any color
pixel (x, y) is just depth[y, x]. That gives the ball's distance directly,
instead of guessing it from how big the ball looks.

Install:  pip install pyrealsense2
"""

import numpy as np

import config

try:
    import pyrealsense2 as rs
except ImportError:
    rs = None


class RealSenseCamera:
    def __init__(self):
        if rs is None:
            raise SystemExit("pyrealsense2 is not installed:\n"
                             "    pip install pyrealsense2\n"
                             "or set USE_REALSENSE = False in config.py")

        w, h, fps = config.REALSENSE_WIDTH, config.REALSENSE_HEIGHT, config.REALSENSE_FPS
        rs_config = rs.config()
        rs_config.enable_stream(rs.stream.color, w, h, rs.format.bgr8, fps)  # BGR like OpenCV
        rs_config.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)

        self.pipeline = rs.pipeline()
        try:
            profile = self.pipeline.start(rs_config)
        except RuntimeError as error:
            raise SystemExit(f"Could not start the RealSense: {error}\n"
                             "Check that it's plugged into a USB 3 port with a USB 3 cable.")

        # Depth comes as integers; multiply by depth_scale to get meters
        self.depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
        # Warp the depth image so its pixels line up with the color image
        self.align = rs.align(rs.stream.color)
        # Factory calibration of the color camera (focal length, image center)
        color_stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
        self.intrinsics = color_stream.get_intrinsics()

        self.depth = None       # latest aligned depth image, in meters
        self.timestamp = None   # latest frame time from the camera's clock, in seconds

    def read(self):
        """Same as cv2.VideoCapture.read(): returns (ok, color_frame)."""
        try:
            frames = self.pipeline.wait_for_frames(timeout_ms=1000)
        except RuntimeError:
            return False, None
        frames = self.align.process(frames)
        color, depth = frames.get_color_frame(), frames.get_depth_frame()
        if not color or not depth:
            return False, None

        self.depth = np.asanyarray(depth.get_data()) * self.depth_scale
        self.timestamp = frames.get_timestamp() / 1000.0  # ms -> s
        return True, np.asanyarray(color.get_data()).copy()

    def ball_position_3d(self, x, y, radius):
        """
        Ball center (X, Y, Z) in meters from the depth image, or None if the
        depth there is missing (holes are common at ball edges and on fast
        motion). Same axes as ball_tracking.py: X right, Y up, Z out from camera.
        """
        if self.depth is None:
            return None

        # Depth of the pixels inside the ball (inner part only: edges are unreliable)
        height, width = self.depth.shape
        r = max(1, int(radius * 0.6))
        x0, x1 = max(0, int(x) - r), min(width, int(x) + r + 1)
        y0, y1 = max(0, int(y) - r), min(height, int(y) + r + 1)
        patch = self.depth[y0:y1, x0:x1]
        valid = patch[(patch > config.DEPTH_MIN_M) & (patch < config.DEPTH_MAX_M)]
        if valid.size < config.DEPTH_MIN_PIXELS:
            return None

        # Depth measures the ball's front surface; its center is one radius further
        z = float(np.median(valid)) + config.BALL_RADIUS_M

        # Pixel + depth -> 3D point, using the factory calibration
        X, Y, Z = rs.rs2_deproject_pixel_to_point(self.intrinsics, [float(x), float(y)], z)
        return X, -Y, Z   # RealSense Y points down, we want up

    def release(self):
        self.pipeline.stop()
