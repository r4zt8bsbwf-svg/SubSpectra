import platform
import threading
import time

RUNNING_ON_PI = platform.system() == "Linux"

if RUNNING_ON_PI:
    import depthai as dai
    import numpy as np
else:
    dai = None
    import numpy as np


class OakDCamera:
    def __init__(self):
        self.frame = None
        self.depth_m = None
        self.depth_frame = None
        self.fps = 0.0

        self.running = False

        # depth sampling settings
        self.MIN_MM = 300
        self.MAX_MM = 8000
        self.DEPTH_PATCH = 5

    def start(self):
        if not RUNNING_ON_PI:
            print("[Camera] Running in simulation mode (Mac)")
            self.running = True
            threading.Thread(target=self._simulate_loop, daemon=True).start()
            return

        print("[Camera] Starting OAK-D Lite (RGB + Depth)")
        self.running = True
        threading.Thread(target=self._oakd_loop, daemon=True).start()

    def _simulate_loop(self):
        while self.running:
            self.frame = np.zeros((480, 640, 3), dtype=np.uint8)
            self.depth_m = 1.0
            self.depth_frame = np.zeros((400, 640), dtype=np.uint16)
            self.fps = 30.0
            time.sleep(1/30)

    # -----------------------------
    # Depth helper (MEDIAN PATCH)
    # -----------------------------
    def _get_depth_at_point(self, depth_frame, x, y):
        h, w = depth_frame.shape[:2]
        r = self.DEPTH_PATCH // 2

        x1 = max(0, x - r)
        y1 = max(0, y - r)
        x2 = min(w, x + r + 1)
        y2 = min(h, y + r + 1)

        roi = depth_frame[y1:y2, x1:x2]

        valid = roi[(roi > self.MIN_MM) & (roi < self.MAX_MM)]

        if valid.size == 0:
            return None

        return int(np.median(valid))

    def _oakd_loop(self):
        pipeline = dai.Pipeline()

        with pipeline:
            # -------- RGB CAMERA --------
            cam_rgb = pipeline.create(dai.node.ColorCamera)
            cam_rgb.setBoardSocket(dai.CameraBoardSocket.RGB)
            cam_rgb.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
            cam_rgb.setInterleaved(False)
            cam_rgb.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)
            cam_rgb.setVideoSize(1280, 720)

            xout_rgb = pipeline.create(dai.node.XLinkOut)
            xout_rgb.setStreamName("rgb")
            cam_rgb.video.link(xout_rgb.input)

            # -------- MONO CAMERAS --------
            left = pipeline.create(dai.node.MonoCamera)
            right = pipeline.create(dai.node.MonoCamera)

            left.setBoardSocket(dai.CameraBoardSocket.LEFT)
            right.setBoardSocket(dai.CameraBoardSocket.RIGHT)

            left.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
            right.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)

            # -------- DEPTH --------
            stereo = pipeline.create(dai.node.StereoDepth)
            stereo.setDefaultProfilePreset(
                dai.node.StereoDepth.PresetMode.HIGH_DENSITY
            )

            stereo.setLeftRightCheck(True)
            stereo.setSubpixel(False)
            stereo.setExtendedDisparity(False)

            # Align depth to RGB
            stereo.setDepthAlign(dai.CameraBoardSocket.RGB)

            left.out.link(stereo.left)
            right.out.link(stereo.right)

            xout_depth = pipeline.create(dai.node.XLinkOut)
            xout_depth.setStreamName("depth")
            stereo.depth.link(xout_depth.input)

        with dai.Device(pipeline) as device:
            q_rgb = device.getOutputQueue(name="rgb", maxSize=1, blocking=False)
            q_depth = device.getOutputQueue(name="depth", maxSize=1, blocking=False)

            prev_time = time.time()
            frame_count = 0

            while self.running:
                try:
                    in_rgb = q_rgb.tryGet()
                    in_depth = q_depth.tryGet()

                    if in_rgb is not None:
                        self.frame = in_rgb.getCvFrame()

                        # FPS calculation
                        now = time.time()
                        dt = now - prev_time
                        if dt > 0:
                            self.fps = 1.0 / dt
                        prev_time = now

                    if in_depth is not None:
                        self.depth_frame = in_depth.getFrame()

                        if self.depth_frame is not None:
                            h, w = self.depth_frame.shape[:2]
                            cx = w // 2
                            cy = h // 2

                            center_mm = self._get_depth_at_point(
                                self.depth_frame, cx, cy
                            )

                            if center_mm is not None:
                                self.depth_m = center_mm / 1000.0
                            else:
                                self.depth_m = None

                except Exception as e:
                    print("[Camera] Error:", e)
                    time.sleep(0.01)

    # -----------------------------
    # Public getters
    # -----------------------------
    def get_frame(self):
        return self.frame

    def get_depth(self):
        return self.depth_m

    def get_depth_frame(self):
        return self.depth_frame

    def get_fps(self):
        return self.fps

    def stop(self):
        self.running = False
