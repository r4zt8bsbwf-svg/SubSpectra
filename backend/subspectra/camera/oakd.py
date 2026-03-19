import platform
import threading
import time

RUNNING_ON_PI = platform.system() == "Linux"

if RUNNING_ON_PI:
    import depthai as dai
else:
    dai = None


class OakDCamera:
    def __init__(self):
        self.frame = None
        self.running = False

    def start(self):
        if not RUNNING_ON_PI:
            print("[Camera] Running in simulation mode (Mac)")
            self.running = True
            threading.Thread(target=self._simulate_loop, daemon=True).start()
            return

        print("[Camera] Starting OAK-D Lite")
        self.running = True
        threading.Thread(target=self._oakd_loop, daemon=True).start()

    def _simulate_loop(self):
        import numpy as np
        while self.running:
            # fake black frame
            self.frame = np.zeros((480, 640, 3), dtype=np.uint8)
            time.sleep(1/30)

    def _oakd_loop(self):
        pipeline = dai.Pipeline()

        cam = pipeline.create(dai.node.ColorCamera)
        cam.setPreviewSize(640, 480)
        cam.setInterleaved(False)
        cam.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)
        cam.setFps(30)

        xout = pipeline.create(dai.node.XLinkOut)
        xout.setStreamName("rgb")
        cam.preview.link(xout.input)

        with dai.Device(pipeline) as device:
            q_rgb = device.getOutputQueue(name="rgb", maxSize=4, blocking=False)

            while self.running:
                in_frame = q_rgb.get()
                self.frame = in_frame.getCvFrame()

    def get_frame(self):
        return self.frame
