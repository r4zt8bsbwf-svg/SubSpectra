import platform
import threading
import time

RUNNING_ON_PI = platform.system() == "Linux"

if RUNNING_ON_PI:
    import depthai as dai
    import numpy as np
else:
    dai = None


class OakDCamera:
    def __init__(self):
        self.frame = None
        self.depth_m = None
        self.running = False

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
        import numpy as np
        while self.running:
            self.frame = np.zeros((2234, 3456, 3), dtype=np.uint8)
            self.depth_m = 1.0
            time.sleep(1/30)

    def _oakd_loop(self):
        pipeline = dai.Pipeline()

        with pipeline:
            # -------- RGB CAMERA --------
            cam = pipeline.create(dai.node.Camera)
            rgb = cam.build()
            rgb_out = rgb.requestOutput((640, 480))
            q_rgb = rgb_out.createOutputQueue()

            # -------- MONO CAMERAS --------
            left = pipeline.create(dai.node.MonoCamera)
            right = pipeline.create(dai.node.MonoCamera)

            left.setBoardSocket(dai.CameraBoardSocket.CAM_B)
            right.setBoardSocket(dai.CameraBoardSocket.CAM_C)

            # -------- DEPTH --------
            stereo = pipeline.create(dai.node.StereoDepth)
            stereo.setDefaultProfilePreset(
                dai.node.StereoDepth.PresetMode.FAST_DENSITY
            )

            left.out.link(stereo.left)
            right.out.link(stereo.right)

            q_depth = stereo.depth.createOutputQueue()

        pipeline.start()

        while self.running:
            try:
                rgb_frame = q_rgb.get().getCvFrame()
                depth = q_depth.get().getFrame()

                self.frame = rgb_frame

                # ---- Center depth ----
                if depth is not None:
                    h, w = depth.shape[:2]
                    center_mm = int(depth[h // 2, w // 2])

                    if center_mm > 0:
                        self.depth_m = center_mm / 1000.0
                    else:
                        self.depth_m = None

            except Exception as e:
                print("[Camera] Error:", e)
                time.sleep(0.01)

    def get_frame(self):
        return self.frame

    def get_depth(self):
        return self.depth_m

    def stop(self):
        self.running = False
