"""
Basketball hoop vision MVP.

Run:
    python camera_test.py

(test.py = this, plus W/A/S/D motor control through the Arduino.)

Ball tracking uses the HSV color range from config.py
(BALL_HSV_LOW / BALL_HSV_HIGH). Set it first with:  python3 calibrate_hsv.py

Cameras (set in config.py, both can be the same camera):
    FACE_CAMERA   -> person (face) detection   (laptop camera)
    USE_REALSENSE -> True: the RealSense does all ball tracking (color + depth)
                     False: camera BALL_CAMERA does it (laptop/webcam, for testing)

Windows with the RealSense:
    "ball camera (RealSense color)"   normal color view + ball tracking
    "ball camera (RealSense depth)"   distance view: near = red, far = blue, black = no reading
    "face camera (laptop)"            laptop camera + person detection

The ball camera faces the shooter, so the ball flies TOWARD it. Distance comes
from the RealSense depth image (or, without depth, from how big the ball
looks), then the code predicts where on the wall (relative to the camera) the
ball will arrive.

Keys:
    q   quit
    m   show/hide the HSV mask (what the color filter keeps, same view as calibrate_hsv.py)
    d   show/hide the RealSense depth image (shown by default)
"""

import cv2

import config
from ball_tracking import BallTracker, detect_ball
from camera import BackgroundCamera, open_ball_camera, open_camera
from facial_detection import FaceDetector

GREEN = (0, 255, 0)
RED = (0, 0, 255)
YELLOW = (0, 255, 255)
LIGHT_BLUE = (255, 200, 0)
PURPLE = (255, 0, 255)
WHITE = (255, 255, 255)


def write_text(frame, text, line_number, color=WHITE):
    """Write a line of text in the top-left corner (line 0, 1, 2, ...)."""
    position = (10, 25 + 25 * line_number)
    cv2.putText(frame, text, position, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)  # outline
    cv2.putText(frame, text, position, cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)


def draw_ball(frame, ball, tracker, wall_hit):
    """Draw the ball, its trail, distance, and predicted wall hit."""
    # The ball itself: circle + center dot
    if ball is None:
        write_text(frame, "Ball: not found", 0, RED)
    else:
        x, y, radius = ball
        cv2.circle(frame, (int(x), int(y)), int(radius), GREEN, 2)
        cv2.circle(frame, (int(x), int(y)), 4, GREEN, -1)
        source = "depth" if tracker.used_depth else "size"
        write_text(frame, f"Ball: {tracker.distance():.2f} m away  "
                          f"(from {source}, radius {radius:.0f}px)", 0, GREEN)

    # Trail of recent positions
    for p1, p2 in zip(tracker.trail, list(tracker.trail)[1:]):
        cv2.line(frame, p1, p2, LIGHT_BLUE, 2)

    # Prediction: where the ball reaches the wall, relative to the camera
    if wall_hit is not None:
        write_text(frame, f"Coming at {wall_hit.approach_speed:.1f} m/s, "
                          f"arrives in {wall_hit.time_left:.2f} s", 1, RED)
        write_text(frame, f"Hits wall at: {wall_hit.x * 100:+.0f} cm right, "
                          f"{wall_hit.y * 100:+.0f} cm up", 2, RED)
    draw_target_map(frame, wall_hit)


def draw_target_map(frame, wall_hit, size=160, range_m=0.5):
    """
    Small square in the bottom-right corner = the 1000 mm x 1000 mm rig,
    drawn the same way round as the video (camera's point of view).
    Yellow cross = the camera. Red dot = where the ball will arrive.
    The square spans +/- range_m meters (0.5 m = 500 mm) in each direction.
    """
    height, width = frame.shape[:2]
    left, top = width - size - 10, height - size - 10
    center = (left + size // 2, top + size // 2)

    cv2.rectangle(frame, (left, top), (left + size, top + size), (40, 40, 40), -1)
    cv2.rectangle(frame, (left, top), (left + size, top + size), WHITE, 1)
    cv2.drawMarker(frame, center, YELLOW, cv2.MARKER_CROSS, 14, 2)
    cv2.putText(frame, "target map", (left + 5, top + 15),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, WHITE, 1)

    if wall_hit is not None:
        pixels_per_meter = size / (2 * range_m)
        dot_x = int(center[0] + wall_hit.x * pixels_per_meter)
        dot_y = int(center[1] - wall_hit.y * pixels_per_meter)  # up = up on screen
        dot_x = min(max(dot_x, left), left + size)              # keep inside the box
        dot_y = min(max(dot_y, top), top + size)
        cv2.circle(frame, (dot_x, dot_y), 7, RED, -1)


def draw_faces(frame, faces):
    for n, (fx, fy, fw, fh) in enumerate(faces, start=1):
        cv2.rectangle(frame, (fx, fy), (fx + fw, fy + fh), PURPLE, 2)
        cv2.putText(frame, f"Person {n}", (fx, fy - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, PURPLE, 2)


def main():
    print(f"Ball HSV range: low {config.BALL_HSV_LOW}, high {config.BALL_HSV_HIGH}")

    # Open the cameras. Without the RealSense, both jobs may share one webcam.
    ball_camera = open_ball_camera()
    same_camera = not config.USE_REALSENSE and config.BALL_CAMERA == config.FACE_CAMERA
    if same_camera:
        face_camera = ball_camera
    else:
        # Separate face camera: read it in the background so its slower
        # frame rate doesn't hold back ball tracking
        face_camera = BackgroundCamera(open_camera(config.FACE_CAMERA))
    realsense = ball_camera if config.USE_REALSENSE else None
    print("Ball camera: " + ("RealSense (color + depth)" if realsense else f"camera {config.BALL_CAMERA}"))

    print(f"Face camera: camera {config.FACE_CAMERA}" + (" (same as ball camera)" if same_camera else ""))

    color_window = "ball camera (RealSense color)" if realsense else "ball camera"
    depth_window = "ball camera (RealSense depth)"
    face_window = "face camera (laptop)"

    tracker = BallTracker()
    face_detector = FaceDetector()
    show_mask = False
    show_depth = realsense is not None

    while True:
        # 1. Grab the newest frames (the ball camera sets the pace)
        ok, ball_frame = ball_camera.read()
        if not ok:
            continue  # camera hiccuped, try again
        if same_camera:
            face_frame = ball_frame
        else:
            ok, face_frame = face_camera.read()
            if not ok:
                continue  # face camera hasn't delivered its first frame yet

        # 2. HSV ball tracking: color mask -> biggest blob -> 3D position -> prediction
        ball, mask = detect_ball(ball_frame)
        frame_height, frame_width = ball_frame.shape[:2]
        if realsense is not None:
            position = realsense.ball_position_3d(*ball) if ball is not None else None
            tracker.update(ball, frame_width, frame_height,
                           now=realsense.timestamp, position_3d=position,
                           focal_length=realsense.intrinsics.fx)  # fallback if depth has holes
        else:
            tracker.update(ball, frame_width, frame_height)
        wall_hit = tracker.predict_wall_hit()

        # 3. Face detection
        faces = face_detector.detect(face_frame)

        # Show what the HSV filter keeps (grab it before drawing on the frame)
        if show_mask:
            cv2.imshow("ball mask", cv2.bitwise_and(ball_frame, ball_frame, mask=mask))
        if show_depth and realsense is not None:
            # Depth is aligned to the color image, so the ball sits at the same pixel
            depth_view = realsense.depth_view()
            if ball is not None:
                x, y, radius = ball
                cv2.circle(depth_view, (int(x), int(y)), int(radius), (255, 255, 255), 2)
                if tracker.distance() is not None:
                    write_text(depth_view, f"Ball: {tracker.distance():.2f} m", 0)
            cv2.imshow(depth_window, depth_view)

        # 4. Draw results (after detecting, so drawings don't confuse the detectors)
        draw_ball(ball_frame, ball, tracker, wall_hit)
        draw_faces(face_frame, faces)

        if same_camera:
            cv2.imshow("camera", ball_frame)
        else:
            cv2.imshow(color_window, ball_frame)
            cv2.imshow(face_window, face_frame)

        # 5. Keyboard
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        if key == ord("m"):
            show_mask = not show_mask
            if not show_mask:
                cv2.destroyWindow("ball mask")
        if key == ord("d") and realsense is not None:
            show_depth = not show_depth
            if not show_depth:
                cv2.destroyWindow(depth_window)

    ball_camera.release()
    if not same_camera:
        face_camera.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
