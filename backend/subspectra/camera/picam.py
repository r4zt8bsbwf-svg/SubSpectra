import platform
import threading
import time
import cv2

RUNNING_ON_PI = platform.system() == "Linux"

import numpy as np

if RUNNING_ON_PI:
    from picamera2 import Picamera2
else:
    Picamera2 = None


class PiCamera:
    def __init__(self):
        self.frame = None
        self.fps = 0.0

        self.running = False

    def start(self):
        if not RUNNING_ON_PI:
            print("[Camera] Simulation mode (Mac)")
            self.running = True
            threading.Thread(target=self._simulate_loop, daemon=True).start()
            return

        print("[Camera] Starting Pi Camera Module 3")
        self.running = True
        threading.Thread(target=self._camera_loop, daemon=True).start()

    def _simulate_loop(self):
        while self.running:
            self.frame = np.zeros((480, 640, 3), dtype=np.uint8)
            self.depth_m = None
            self.depth_frame = None
            self.fps = 30.0
            time.sleep(1/30)

    def _camera_loop(self):
        try:
            picam2 = Picamera2()

            config = picam2.create_video_configuration(
                main={"size": (480, 360), "format": "RGB888"},
                controls={"ScalerCrop": (0, 0, 4608, 2592)}
            )

            picam2.configure(config)
            picam2.start()
            
            picam2.set_controls({
                "AwbEnable": False,
                "ColourGains": (1.8, 1.5),
                "AfMode": 2
            })

            prev_time = time.time()
            frame_count = 0

            while self.running:
                frame = picam2.capture_array()

                if frame is not None:
                    # Convert RGB → BGR for OpenCV consistency
                    frame = frame[:, :, ::-1]  # RGB → BGR

                    # color correction
                    frame = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
                    l, a, b = cv2.split(frame)

                    a = cv2.add(a, 5)   # reduce green
                    b = cv2.add(b, 5)   # warm slightly

                    frame = cv2.merge((l, a, b))
                    frame = cv2.cvtColor(frame, cv2.COLOR_LAB2BGR)

                    self.frame = frame

                    # FPS calculation
                    frame_count += 1
                    if frame_count >= 10:
                        now = time.time()
                        self.fps = frame_count / (now - prev_time)
                        prev_time = now
                        frame_count = 0

                time.sleep(0.01)

        except Exception as e:
            print("[Camera] Error:", e)
            self.running = False

    # -----------------------------
    # Public getters (unchanged API)
    # -----------------------------
    def get_frame(self):
        return self.frame

    def get_fps(self):
        return self.fps

    def stop(self):
        self.running = False
