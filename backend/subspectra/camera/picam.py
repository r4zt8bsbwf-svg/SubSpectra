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
                sensor={"output_size": (4608, 2592)}
            )

            picam2.configure(config)
            picam2.start()
            
            picam2.set_controls({
                "AwbEnable": True,
                "AwbMode": 0,
                "AfMode": 2,
                "ScalerCrop": (0, 0, 4608, 2592)
            })

            prev_time = time.time()
            frame_count = 0

            while self.running:
                frame = picam2.capture_array()

                if frame is not None:
                    # Convert RGB → BGR for OpenCV consistency
                    frame = frame[:, :, ::-1]  # RGB → BGR

                    # --- Color correction matrix (camera calibration style) ---
                    M = np.array([
                        [1.15, -0.05, -0.10],   # Red channel
                        [-0.05, 1.10, -0.05],   # Green channel
                        [-0.05, -0.10, 1.20]    # Blue channel
                    ])

                    frame = cv2.transform(frame, M)

                    # clamp
                    frame = np.clip(frame, 0, 255).astype(np.uint8)

                    # contrast / brightness
                    frame = cv2.convertScaleAbs(frame, alpha=1.1, beta=8)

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
