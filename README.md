# Basketball Hoop – Computer Vision Starter

Tracks an orange basketball and detects people's faces with plain OpenCV,
running on a laptop. The laptop camera is for person identification and a
USB camera is for ball tracking. For now, the laptop camera does both.

| File | What it does |
|---|---|
| `config.py` | Settings: cameras, ball color, filters |
| `camera.py` | Opens the cameras (webcam or RealSense, per `config.py`) |
| `realsense_camera.py` | Intel RealSense D435i: color + depth, ball distance from depth |
| `ball_tracking.py` | Finds the ball, tracks velocity, predicts the hoop crossing |
| `facial_detection.py` | Finds faces |
| `main.py` | Runs everything and shows the video |
| `calibrate_hsv.py` | Helps you find your ball's color values |

## Setup

```bash
python -m venv .venv
.venv\Scripts\activate          # Windows  (Mac/Linux: source .venv/bin/activate)
pip install -r requirements.txt
```

Use Python 3.9–3.13, and keep OpenCV below version 5 (OpenCV 5 removed the
face detector used here).

## Run

```bash
python calibrate_hsv.py   # 1. tune the ball color, copy the printed values into config.py
python main.py            # 2. run it (q = quit, m = show color mask)
```

Cameras are set in `config.py`: `FACE_CAMERA = 0` is the laptop camera. When
the USB camera is plugged in, set `BALL_CAMERA = 1` (try `2` if it opens the
wrong camera, e.g. an iPhone Continuity Camera). With two cameras you get two
windows: "face camera" and "ball camera".

## Using the RealSense D435i

Set `USE_REALSENSE = True` in `config.py`. The RealSense then does all ball
tracking (color image for finding the ball, depth image for its distance),
and `FACE_CAMERA` (laptop camera) still does faces. Set it to `False` to test
with a normal webcam at `BALL_CAMERA`.

- Plug it into a **USB 3** port with a USB 3 cable.
- Re-run `calibrate_hsv.py` with the RealSense: its colors differ from the laptop camera's.
  It shows three windows: **color** (hover the mouse over the ball to read its HSV
  values and depth), **HSV mask** (with the sliders), and **depth**.
- `main.py` shows the RealSense color view, the RealSense depth view (press **d**
  to hide/show it) and the laptop camera with person detection. The ball text says
  "from depth" or "from size" (fallback when depth has holes on the ball).

## How it works

**Ball detection:** Convert the image to HSV, where hue is the color, which
makes "orange" easy to pick out even when brightness changes. Keep only the
orange pixels, clean up the noise (erode/dilate), find the blob outlines
(contours), and take the biggest one. Its center comes from `cv2.moments`.

**Tracking:** Remember the last ~20 ball positions. Velocity comes from the
last two positions. If the ball disappears for a few frames, the history is
kept; after that it resets.

**Distance (front view):** The ball camera faces the shooter, so the ball
flies toward it. A ball of known size looks bigger the closer it is
(pinhole camera model): `distance = FOCAL_LENGTH_PX × BALL_RADIUS_M / radius_px`. Both numbers are
hardcoded in `config.py`.
The ball's offset from the image center, scaled by that distance, gives its
real left/right and up/down position in meters.

**Prediction:** Fit the recent 3D positions with projectile motion (constant
speed sideways and toward the camera, gravity pulling down) and solve for when
the distance reaches 0. That's where the ball arrives on the wall, relative to
the camera. It's shown as text and as a red dot on the "target map" in the
corner (1000 mm × 1000 mm, the size of the rig, centered on the camera).

**Faces:** OpenCV's built-in Haar cascade face detector, run every 5th frame
to save CPU. Faces are labeled "Person 1, 2…" from left to right.

## Calibrating the ball color

Hold the ball in front of the camera under your real lighting. Drag the
sliders until only the ball is visible and everything else is black:
- background showing up → raise **S low**
- the ball's shadowed side missing → lower **V low**

Press q and paste the printed values into `config.py`.

## Ideas for later
- Lock the camera's exposure and white balance so the colors stay stable.
- Only search near the ball's last position, which is faster and avoids
  false detections.
- Add a Kalman filter for smoother tracking through missed frames.
- Tell shooters apart by shirt color.
- The camera rides on the moving gantry, so the predicted hit is relative to
  the camera's current position. Add the gantry position to get wall coordinates.
- If the camera is tilted, measure the tilt and rotate the 3D positions.
