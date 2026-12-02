"""
Intel RealSense D435i as the ball camera: color video + depth at the same time.

The color image goes to the same HSV ball detector as the laptop camera.
The depth image is aligned to the color image, so the depth of any color
pixel (x, y) is just depth[y, x]. That gives the ball's distance directly,
instead of guessing it from how big the ball looks.

Install:  pip install pyrealsense2
"""

import cv2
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

        devices = rs.context().query_devices()
        if len(devices) == 0:
            raise SystemExit("No RealSense found. Plug it in (USB 3 port + USB 3 cable), "
                             "or set USE_REALSENSE = False in config.py")
        device = devices[0]
        usb = device.get_info(rs.camera_info.usb_type_descriptor)
        sensors = [s.get_info(rs.camera_info.name) for s in device.query_sensors()]
        print(f"RealSense: {device.get_info(rs.camera_info.name)}, USB {usb}, "
              f"firmware {device.get_info(rs.camera_info.firmware_version)}")
        if "RGB Camera" not in sensors:
            raise SystemExit(
                f"The RealSense is connected but its color camera isn't available "
                f"(sensors found: {sensors}, USB {usb}).\n"
                "Ball tracking needs the color camera. Fix:\n"
                "  1. Plug it into a USB 3 port (blue or marked SS) with a USB 3 cable.\n"
                "  2. If it still says USB 2, update the firmware with Intel RealSense Viewer.")
        if usb.startswith("2"):
            print("WARNING: RealSense is on USB 2: lower frame rates only. Use a USB 3 port + cable.")

        # Try the frame rate from config.py first, then slower ones (USB 2 can't do 60 fps)
        w, h = config.REALSENSE_WIDTH, config.REALSENSE_HEIGHT
        self.pipeline = rs.pipeline()
        profile = None
        for fps in dict.fromkeys([config.REALSENSE_FPS, 30, 15, 6]):
            rs_config = rs.config()
            rs_config.enable_stream(rs.stream.color, w, h, rs.format.bgr8, fps)  # BGR like OpenCV
            rs_config.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)
            try:
                profile = self.pipeline.start(rs_config)
                break
            except RuntimeError as error:
                print(f"RealSense: {w}x{h} @ {fps} fps not available ({error})")
        if profile is None:
            raise SystemExit("Could not start the RealSense at any frame rate.\n"
                             "Check that it's plugged into a USB 3 port with a USB 3 cable.")
        print(f"RealSense: color + depth at {w}x{h} @ {fps} fps")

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

    def depth_view(self):
        """
        The latest depth image as a color picture for display:
        near = red, far = blue, no reading = black. Scaled from 0 to DEPTH_MAX_M.
        Same size as the color image (it's aligned), so you can draw on both
        with the same pixel coordinates.
        """
        if self.depth is None:
            return None
        near_bright = 255 - np.clip(self.depth / config.DEPTH_MAX_M * 255, 0, 255)
        view = cv2.applyColorMap(near_bright.astype(np.uint8), cv2.COLORMAP_JET)
        view[self.depth == 0] = 0   # no depth reading (holes, too close, shiny surfaces)
        return view

    def depth_at(self, x, y):
        """Depth in meters at pixel (x, y), or None if there's no reading."""
        if self.depth is None:
            return None
        d = float(self.depth[int(y), int(x)])
        return d if d > 0 else None

    def release(self):
        self.pipeline.stop()
