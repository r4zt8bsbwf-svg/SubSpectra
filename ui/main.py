import sys
import json
import socket
import threading
import numpy as np
import pyqtgraph.opengl as gl
from PySide6.QtWidgets import QVBoxLayout
from PySide6.QtGui import QImage, QPixmap
import cv2
import time
import sys
import os

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BACKEND_PATH = os.path.join(BASE_DIR, "backend")

if BACKEND_PATH not in sys.path:
    sys.path.append(BACKEND_PATH)

from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget
)
from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QPainter, QColor, QFont
from subspectra.control.ps5_controller import PS5Controller

USE_LOCAL = True #False

PI_IP = "127.0.0.1" if USE_LOCAL else "192.168.2.2"
PI_PORT = 5055
VIDEO_PORT = 5056


# ---------------- Network Client ---------------- #

class PiClient:
    def __init__(self):
        self.sock = None
        self.connected = False
        self.lock = threading.Lock()
        self.latest_data = {}

    def connect(self):
        print("Connecting to Pi...")

        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.settimeout(1.0)
            
            self.sock.connect((PI_IP, PI_PORT))

            # Once connected, remove timeout for normal operation
            self.sock.settimeout(None)
            self.connected = True
            
            print("Connected to backend")
            
            threading.Thread(target=self.receive_loop, daemon=True).start()

        except Exception as e:
            print("Connection failed:", e)
            self.connected = False

    def receive_loop(self):
        print("Receive thread started")
        buffer = ""
        self.sock.settimeout(0.5)

        while self.connected:
            try:
                chunk = self.sock.recv(4096)
                if not chunk:
                    self.connected = False
                    break

                buffer += chunk.decode()

                # Process full lines only
                while "\n" in buffer:
                    line, buffer = buffer.split("\n", 1)
                    line = line.strip()
                    if not line:
                        continue

                    try:
                        pkt = json.loads(line)
                        with self.lock:
                            self.latest_data = pkt
                    except json.JSONDecodeError:
                        # Ignore partial/bad packet
                        pass

            except socket.timeout:
                continue
            except Exception:
                self.connected = False
                break
            
    def get_latest(self):
        with self.lock:
            return dict(self.latest_data)
            
    def send_control(self, control_dict):
        if not self.connected or not self.sock:
            return
    
        try:
            msg = json.dumps({
                "type": "control",
                "data": control_dict
            }) + "\n"
        
            self.sock.sendall(msg.encode("utf-8"))
        
        except Exception as e:
            print("Control send failed:", e)
            self.connected = False
            
class VideoClient:
    def __init__(self):
        self.sock = None
        self.connected = False
        self.lock = threading.Lock()
        self.latest_frame = None

    def connect(self):
        if not self.connected:
            print("Connecting to video stream...")

        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.connect((PI_IP, VIDEO_PORT))

            self.connected = True
            threading.Thread(target=self.receive_loop, daemon=True).start()

        except Exception as e:
            if self.connected:
                print("Video connection failed:", e)
            self.connected = False

    def receive_loop(self):
        buffer = b""

        while self.connected:
            try:
                # Receive frame size
                while len(buffer) < 4:
                    buffer += self.sock.recv(4096)

                size = int.from_bytes(buffer[:4], byteorder="big")
                buffer = buffer[4:]

                # Receive full frame
                while len(buffer) < size:
                    buffer += self.sock.recv(4096)

                frame_data = buffer[:size]
                buffer = buffer[size:]

                np_arr = np.frombuffer(frame_data, np.uint8)
                frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

                if frame is not None:
                    with self.lock:
                        self.latest_frame = frame

            except Exception:
                self.connected = False
                break

    def get_frame(self):
        with self.lock:
            return self.latest_frame

class OrientationWidget(gl.GLViewWidget):
    def __init__(self, stl_path):
        super().__init__()

        self.setBackgroundColor((20, 20, 20))
        self.opts['distance'] = 5

        from stl import mesh

        # Load STL
        stl_mesh = mesh.Mesh.from_file(stl_path)
        vertices = stl_mesh.vectors.reshape(-1, 3)

        # ---- Compute center ----
        min_vals = vertices.min(axis=0)
        max_vals = vertices.max(axis=0)
        center = (min_vals + max_vals) / 2.0

        # Permanently recenter vertices
        vertices = vertices - center

        faces = np.arange(len(vertices)).reshape(-1, 3)
        mesh_data = gl.MeshData(vertexes=vertices, faces=faces)

        self.mesh_item = gl.GLMeshItem(
            meshdata=mesh_data,
            smooth=False,
            color=(0.0, 1.0, 0.0, 0.7),
            shader='shaded',
            drawEdges=True
        )

        self.addItem(self.mesh_item)

        # ---- Compute scale ----
        size = max_vals - min_vals
        max_dim = max(size)
        self.base_scale = 4.0 / max_dim

        # Initial transform
        self.mesh_item.scale(
            self.base_scale,
            self.base_scale,
            self.base_scale
        )

        # Orientation state
        self.roll = 0
        self.pitch = 0
        self.yaw = 0

    def set_orientation(self, roll, pitch, yaw):
        roll = roll or 0
        pitch = pitch or 0
        yaw = yaw or 0

        # Only update if change is meaningful
        if abs(self.roll - roll) < 0.01 and \
           abs(self.pitch - pitch) < 0.01 and \
           abs(self.yaw - yaw) < 0.01:
           return

        self.roll = roll
        self.pitch = pitch
        self.yaw = yaw

        self.update_model()

    def update_model(self):
        self.mesh_item.resetTransform()

        # Apply scale first
        self.mesh_item.scale(
            self.base_scale,
            self.base_scale,
            self.base_scale
        )

        # Then apply rotations
        self.mesh_item.rotate(self.roll, 1, 0, 0)
        self.mesh_item.rotate(self.pitch, 0, 1, 0)
        self.mesh_item.rotate(self.yaw, 0, 0, 1)

# ---------------- Main Display Widget ---------------- #

class DisplayWidget(QWidget):
    def __init__(self, client, video_client, main_window):
        super().__init__()
        self.client = client
        self.video_client = video_client
        self.setMinimumSize(1280, 720)
        self.main_window = main_window

        self.timer = QTimer()
        self.timer.timeout.connect(self.update_orientation)
        self.timer.start(40)
        
        self.sim_roll = 0
        self.sim_pitch = 0
        self.sim_yaw = 0
        
    def resizeEvent(self, event):
        super().resizeEvent(event)

        if hasattr(self.parent(), "orientation"):
            height = self.height()
            self.parent().orientation.setGeometry(20, height - 270, 250, 250)
            
    def update_orientation(self):
        self.cached_data = self.client.get_latest()
        data = self.cached_data
        
        status = data.get("status", {})
        camera_active = status.get("camera_active", False)
        self.parent().camera_available = camera_active
        
        if self.client.connected:
            pi_data = data.get("pi", {})
            orientation = pi_data.get("orientation", {})
            
            roll = orientation.get("roll", 0)
            pitch = orientation.get("pitch", 0)
            yaw = orientation.get("yaw", 0)
            
        else:
            self.sim_roll += 1
            self.sim_pitch += 0.5
            self.sim_yaw += 0.2
            
            roll = self.sim_roll
            pitch = self.sim_pitch
            yaw = self.sim_yaw
            
        self.parent().orientation.set_orientation(roll, pitch, yaw)
        
        self.update()
            
    def paintEvent(self, event):
        painter = QPainter(self)
        try:

            width = self.width()
            height = self.height()
        
            # ---- Camera Background (Black for now) ----
            data = getattr(self, "cached_data", {})
        
            frame = self.video_client.get_frame()

            if frame is not None:
                h, w, ch = frame.shape
                bytes_per_line = ch * w

                qimg = QImage(
                    frame.data,
                    w,
                    h,
                    bytes_per_line,
                    QImage.Format_BGR888
                )

                painter.drawImage(0, 0, qimg)
            
            arduino = data.get("arduino", {}) if self.client.connected else {}

            # ---- Sensor Column (Top Left) ----
            painter.setPen(QColor(0, 255, 0))
            painter.setFont(QFont("Courier", 16))

            y = 40
            painter.drawText(20, y, "SubSpectra Sensors")
            y += 30

            # Ultrasonic
            painter.drawText(20, y, f"Ultrasonic: {arduino.get('ultrasonic_cm', '--')} cm")
            y += 25

            # pH
            painter.drawText(20, y, f"pH: {arduino.get('ph', '--')}")
            y += 25

            # TDS
            painter.drawText(20, y, f"TDS: {arduino.get('tds', '--')} ppm")
            y += 25

            # Pressure
            depth = data.get("pi", {}).get("depth_m", "--")
            painter.drawText(20, y, f"Depth: {depth} m")
            y += 25

            # Temperature
            temp = arduino.get("temp_c", "--")
            painter.drawText(20, y, f"Water Temp: {temp} °C")
            y += 25

            # ---- CPU Temp Placeholder ----
            cpu_temp = data.get("pi", {}).get("cpu_temp", "--")
            painter.drawText(20, y, f"CPU Temp: {cpu_temp} °C")
            y += 25

            # ---- Connection Status ----
            painter.drawText(20, y, f"Pi Connected: {self.client.connected}")
            y += 25
        
            mode = "LIVE" if self.client.connected else "SIM"
            painter.drawText(20, y, f"Mode: {mode}")
            y += 25

            # ---- Motor Visualization (Bottom Right) ----
            if self.client.connected:
                motors = arduino.get("motors", {})
            else:
                motors = getattr(self.main_window, "last_motors", {
                    "large": [0,0,0,0],
                    "small": [0,0,0,0]
                })

            large = motors.get("large", [0,0,0,0])
            small = motors.get("small", [0,0,0,0])

            motor_area_width = 260
            motor_area_height = 380

            area_x = width - motor_area_width - 40
            area_y = height - motor_area_height - 40

            painter.setPen(QColor(0,255,0))
            painter.drawRect(area_x, area_y, motor_area_width, motor_area_height)
            painter.drawText(area_x + 10, area_y - 10, "Motors")

            # ---- Small motors (outer 4 corners) ----
            small_bar_w = 18
            small_bar_h = 80

            small_positions = [
                (area_x + 10, area_y + 10),                                  # FL
                (area_x + motor_area_width - 30, area_y + 10),               # FR
                (area_x + 10, area_y + motor_area_height - 90),              # RL
                (area_x + motor_area_width - 30, area_y + motor_area_height - 90) # RR
            ]

            for i, (mx, my) in enumerate(small_positions):
                val = small[i]

                center_y = my + small_bar_h // 2
                painter.drawRect(mx, my, small_bar_w, small_bar_h)

                max_fill = small_bar_h // 2
                fill = int(val * max_fill)

                if fill >= 0:
                    painter.fillRect(
                        mx,
                        center_y - fill,
                        small_bar_w,
                        fill,
                        QColor(0,255,0)
                    )
                else:
                    painter.fillRect(
                        mx,
                        center_y,
                        small_bar_w,
                        -fill,
                        QColor(255,0,0)
                    )

            # ---- Large motors (inner rectangle) ----
            large_bar_w = 24
            large_bar_h = 130

            inner_left_x  = area_x + 60
            inner_right_x = area_x + motor_area_width - 90
            front_y = area_y + 50
            rear_y  = area_y + motor_area_height - 180

            large_positions = [
                (inner_left_x,  front_y),   # Front Left
                (inner_right_x, front_y),   # Front Right
                (inner_left_x,  rear_y),    # Rear Left
                (inner_right_x, rear_y)     # Rear Right
            ]

            for i, (mx, my) in enumerate(large_positions):
                val = large[i]

                painter.save()
            
                cx = mx + large_bar_w/2
                cy = my + large_bar_h/2
            
                painter.translate(cx, cy)

                # Angle front motors inward 30°
                if i == 0:  # Front Left
                    painter.rotate(30)
                elif i == 1:
                    painter.rotate(-30)
                
                elif i == 2:
                    painter.rotate(-30)
                elif i == 3:
                    painter.rotate(30)
                
                painter.translate(-cx, -cy)
            
                center_y = my + large_bar_h // 2
                painter.drawRect(mx, my, large_bar_w, large_bar_h)
            
                max_fill = large_bar_h // 2
                fill = int(val * max_fill)
            
                if fill >= 0:
                    painter.fillRect(
                        mx,
                        center_y,
                        large_bar_w,
                        -fill,
                        QColor(255,0,0)
                    )
                else:
                    painter.fillRect(
                        mx,
                        center_y,
                        large_bar_w,
                        -fill,
                        QColor(255,0,0)
                        )
            
                painter.restore()
            
        finally:
            painter.end()

# ---------------- Main Window ---------------- #

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        
        self.camera_available = False

        self.setWindowTitle("SubSpectra Topside")
        self.showFullScreen()

        self.client = PiClient()
        self.video_client = VideoClient()
        
        self.last_motors = {
            "large": [0,0,0,0],
            "small": [0,0,0,0]
        }
        
        self.display = DisplayWidget(self.client, self.video_client, self)
        self.setCentralWidget(self.display)

        self.orientation = OrientationWidget("SubSpectra_v3.stl")
        self.orientation.setParent(self.display)
        self.orientation.setGeometry(20, self.height() - 270, 250, 250)
        self.orientation.show()

        # Auto reconnect
        self.connect_timer = QTimer()
        self.connect_timer.timeout.connect(self.try_connect)
        self.connect_timer.start(2000)
        self.controller_timer = QTimer()
        self.controller_timer.timeout.connect(self.poll_controller)
        self.controller_timer.start(20)  # 50 Hz
        
        self.controller = PS5Controller()
        
        self.control_thread = threading.Thread(
            target=self.control_loop,
            daemon=True
        )
        self.control_thread.start()

    def try_connect(self):
        if not self.client.connected:
            self.client.connect()

        if self.camera_available and not self.video_client.connected:
            self.video_client.connect()
            
    def control_loop(self):
        print("[UI] Controller loop started")
    
        while True:
            try:
                # ---- GET INPUTS ----
                axes = self.controller.get_axes()

                # ---- MAP TO MOTORS (simple version for now) ----
                # You can refine this later
                forward = axes.get("forward", 0)
                turn = axes.get("yaw", 0)
                vertical = axes.get("vertical", 0)

                large = [
                    forward + turn,
                    forward - turn,
                    forward + turn,
                    forward - turn
                ]

                small = [
                    vertical,
                    vertical,
                    vertical,
                    vertical
                ]

                # clamp
                large = [max(-1, min(1, x)) for x in large]
                small = [max(-1, min(1, x)) for x in small]

                # ---- SEND ----
                motors = {
                    "large": large,
                    "small": small
                }
                    
                self.last_motors = motors
                    
                self.client.send_control({
                    "motors": motors
                })
    
            except Exception as e:
                print("[UI] Control error:", e)

            time.sleep(0.05)  # 20 Hz
            
    def poll_controller(self):
        try:
            self.controller.poll()
        except Exception as e:
            print("[UI] Controller poll error:", e)
    
# ---------------- Entry ---------------- #

if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec())
