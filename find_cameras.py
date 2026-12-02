"""
Shows every camera OpenCV can open, one window each, titled with its index.
Find the laptop camera and put its number in config.py as FACE_CAMERA.
(The RealSense shows up here too, as extra indices: don't pick those.)

Run:  python find_cameras.py      (any key = quit)
"""

import cv2

cv2.utils.logging.setLogLevel(cv2.utils.logging.LOG_LEVEL_ERROR)


def main():
    cameras = {}
    for index in range(5):
        cap = cv2.VideoCapture(index)
        ok = cap.isOpened() and cap.read()[0]
        print(f"camera {index}: {'works' if ok else 'no picture'}")
        if ok:
            cameras[index] = cap
        else:
            cap.release()

    while cameras:
        for index, cap in cameras.items():
            ok, frame = cap.read()
            if ok:
                cv2.imshow(f"camera {index}", frame)
        if cv2.waitKey(30) != -1:
            break

    for cap in cameras.values():
        cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
