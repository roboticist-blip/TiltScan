"""One interface for USB (OpenCV) and CSI (Picamera2) cameras.

Switch with `camera.source: usb|csi` in config.yaml; nothing else changes.
Every frame is returned with a time.monotonic() timestamp, the same clock the
lidar uses, which is what makes camera<->lidar fusion possible later.
"""
import time


class Camera:
    def __init__(self, source="usb", usb_index=0, width=1280, height=720, fps=15):
        self.source = source
        if source == "usb":
            import cv2
            self.cap = cv2.VideoCapture(usb_index, cv2.CAP_V4L2)
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # must come before size
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            self.cap.set(cv2.CAP_PROP_FPS, fps)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            if not self.cap.isOpened():
                raise RuntimeError("USB camera not opened")
            w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)); h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            if (w, h) != (width, height):
                print(f"[camera] asked {width}x{height}, got {w}x{h}")
        elif source == "csi":
            from picamera2 import Picamera2   # sudo apt install python3-picamera2
            self.pc = Picamera2()
            cfg = self.pc.create_video_configuration(
                main={"size": (width, height), "format": "BGR888"},
                controls={"FrameRate": fps})
            self.pc.configure(cfg)
            self.pc.start()
        else:
            raise ValueError("camera.source must be 'usb' or 'csi'")

    def read(self):
        """Returns (t_monotonic, BGR ndarray) or (None, None)."""
        if self.source == "usb":
            ok, img = self.cap.read()
            t = time.monotonic()
            return (t, img) if ok else (None, None)
        img = self.pc.capture_array()
        return time.monotonic(), img

    def close(self):
        if self.source == "usb":
            self.cap.release()
        else:
            self.pc.stop()
