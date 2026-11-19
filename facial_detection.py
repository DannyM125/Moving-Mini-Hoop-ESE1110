"""
Face detection with OpenCV's built-in Haar cascade.

Faces are numbered left to right ("Person 1", "Person 2"...). This is the
starting point for telling shooters apart later.
"""

import cv2

import config


class FaceDetector:
    def __init__(self):
        if not hasattr(cv2, "CascadeClassifier"):
            raise SystemExit('OpenCV 5 removed face detection. Fix with:\n'
                             '    python3 -m pip install "opencv-python>=4.8,<5"')
        path =cv2.data.haarcascades + "haarcascade_frontalface_default.xml"
        self.cascade = cv2.CascadeClassifier(path)
        self.frame_count = 0
        self.faces = []

    def detect(self, frame):
        """Return a list of (x, y, w, h) boxes, sorted left to right."""
        # Only run every N frames and reuse the last result in between
        self.frame_count += 1
        if self.frame_count % config.FACE_DETECT_EVERY_N_FRAMES == 1:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            found = self.cascade.detectMultiScale(gray, scaleFactor=1.1,
                                                  minNeighbors=5, minSize=(40, 40))
            self.faces = sorted(found, key=lambda f: f[0])
        return self.faces
