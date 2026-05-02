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
import os

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

DATA_DIR = os.path.join(BASE_DIR, "data")
PICTURES_DIR = os.path.join(DATA_DIR, "pictures")
VIDEO_DIR = os.path.join(DATA_DIR, "video")
SENSOR_DIR = os.path.join(DATA_DIR, "sensors")

for d in [DATA_DIR, PICTURES_DIR, VIDEO_DIR, SENSOR_DIR]:
    os.makedirs(d, exist_ok=True)

BACKEND_PATH = os.path.join(BASE_DIR, "backend")

if BACKEND_PATH not in sys.path:
    sys.path.append(BACKEND_PATH)

from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget
)
from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QPainter, QColor, QFont
from subspectra.control.ps5_controller import PS5Controller

USE_LOCAL = False #True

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
            
        if self.sock:
            try:
                self.sock.close()
            except:
                pass

        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.settimeout(0.5)
            result = self.sock.connect_ex((PI_IP, PI_PORT))
            
            if result != 0:
                raise ConnectionError("Failed to connect")
                
            self.connected = True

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
        self.sock.settimeout(1.0)

        while self.connected:
            try:
                chunk = self.sock.recv(4096)

                if not chunk:
                    raise ConnectionError("Backend disconnected")

                buffer += chunk.decode()

                while "\n" in buffer:
                    line, buffer = buffer.split("\n", 1)
                    line = line.strip()

                    if not line:
                        continue

                    try:
                        pkt = json.loads(line)
                        with self.lock:
                            self.latest_data = pkt
                    except:
                        pass

            except socket.timeout:
                continue

            except Exception as e:
                print("[UI] Backend disconnected:", e)
                self.connected = False
                self.latest_data = {}
                self.sock = None
                break
            
    def get_latest(self):
        with self.lock:
            return dict(self.latest_data)
    
    def _safe_send(self, msg):
        try:
            self.sock.sendall(msg.encode("utf-8"))
        except Exception as e:
            print("Control send failed:", e)
            self.connected = False
            try:
                self.sock.close()
            except:
                pass
            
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
            try:
                self.sock.close()
            except:
                pass
    
def format_time(seconds):
    hours = seconds // 3600
    minutes = (seconds % 3600) // 60
    secs = seconds % 60
    return f"{hours:02}:{minutes:02}:{secs:02}"
            
class VideoClient:
    def __init__(self):
        self.sock = None
        self.connected = False
        self.lock = threading.Lock()
        self.latest_frame = None
        self.latest_depth = None
    
    def get_depth(self):
        with self.lock:
            return self.latest_depth

    def connect(self):
        if not self.connected:
            print("Connecting to video stream...")

        try:
            if self.sock:
                try:
                    self.sock.close()
                except:
                    pass
                    
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.settimeout(1.0)
            self.sock.connect((PI_IP, VIDEO_PORT))

            self.connected = True
            threading.Thread(target=self.receive_loop, daemon=True).start()
            self.latest_frame = None

        except Exception as e:
            print("[UI] Video connection failed:", e)
            self.connected = False

    def receive_loop(self):
        buffer = b""
        self.sock.settimeout(1.0)

        while self.connected:
            try:
                chunk = self.sock.recv(4096)

                if not chunk:
                    raise ConnectionError("Video disconnected")

                buffer += chunk
                if len(buffer) > 5_000_000:
                    buffer = b""
                while len(buffer) >= 7:
                    tag = buffer[:3]
                    size = int.from_bytes(buffer[3:7], byteorder="big")

                    if len(buffer) < 7 + size:
                        break

                    frame_data = buffer[7:7+size]
                    buffer = buffer[7+size:]

                    np_arr = np.frombuffer(frame_data, np.uint8)
                    frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

                    if frame is not None:
                        with self.lock:
                            if tag == b'RGB':
                                self.latest_frame = frame
                            elif tag == b'DEP':
                                self.latest_depth = frame

            except socket.timeout:
                continue

            except Exception as e:
                print("[UI] Video disconnected:", e)
                self.connected = False
                self.latest_frame = None
                self.latest_depth = None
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
        if abs(self.roll - roll) < 0.01 and abs(self.pitch - pitch) < 0.01 and abs(self.yaw - yaw) < 0.01:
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
        self.timer.start(30)
        
        self.sim_roll = 0
        self.sim_pitch = 0
        self.sim_yaw = 0
        
        self.last_valid_frame = None
        self.last_depth_frame = None
        
    def resizeEvent(self, event):
        super().resizeEvent(event)

        if hasattr(self.parent(), "orientation"):
            height = self.height()
            self.parent().orientation.setGeometry(20, height - 270, 250, 250)
            
    def update_orientation(self):
        self.cached_data = self.client.get_latest()
        data = self.cached_data
        
        camera = data.get("camera", {})
        
        self.camera_depth = camera.get("depth_m")
        self.camera_fps = camera.get("fps")
        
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
            
        visible = getattr(self.main_window, "hud_enabled", True)
        
        if visible != self.parent().orientation.isVisible():
            self.parent().orientation.setVisible(visible)
        
        if visible:
            self.parent().orientation.set_orientation(roll, pitch, yaw)
        
        self.update()
        
        if getattr(self.main_window, "data_logging", False):
            if not hasattr(self, "_last_log_time"):
                self._last_log_time = 0

            if time.time() - self._last_log_time > 0.25:
                self._last_log_time = time.time()

                self.main_window.data_log.append({
                    "time": time.time() - self.main_window.data_start_time,
                    "depth": data.get("pi", {}).get("depth_m"),
                    "temp": data.get("arduino", {}).get("temp_c"),
                    "ph": data.get("arduino", {}).get("ph"),
                    "tds": data.get("arduino", {}).get("tds"),
                })
            
    def paintEvent(self, event):
        painter = QPainter(self)
        try:

            width = self.width()
            height = self.height()
        
            # ---- Camera Background (Black for now) ----
            data = getattr(self, "cached_data", {})
        
            frame = self.video_client.get_frame()

            if frame is not None:
                self.last_valid_frame = frame.copy()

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

                scaled = qimg.scaled(
                    width,
                    height,
                    Qt.KeepAspectRatioByExpanding,
                    Qt.SmoothTransformation
                )

                x = (scaled.width() - width) // 2
                y = (scaled.height() - height) // 2

                painter.drawImage(0, 0, scaled, x, y, width, height)

            else:
                # ---- BLACK BACKGROUND ----
                painter.fillRect(0, 0, width, height, QColor(0, 0, 0))

                # ---- RECONNECT MESSAGE ----
                dots = int(time.time() * 2) % 4  # cycles 0–3
                msg = "Attempting to Reconnect" + "." * dots

                painter.setPen(QColor(0, 255, 0))
                painter.setFont(QFont("Courier", 24))

                painter.drawText(
                    0, 0, width, height,
                    Qt.AlignCenter,
                    msg
                )
                
            # ---- Depth View (Above IMU) ----
            depth_frame = self.video_client.get_depth()

            if depth_frame is not None:
                self.last_depth_frame = depth_frame.copy()
            else:
                depth_frame = self.last_depth_frame

            box_w = 200
            box_h = 150
            box_x = 20
            box_y = height - 270 - box_h - 30  # above IMU

            painter.setPen(QColor(0,255,0))
            painter.drawRect(box_x, box_y, box_w, box_h)
            painter.drawText(box_x + 5, box_y + 15, "Depth")

            if depth_frame is not None:
                if len(depth_frame.shape) == 2:
                    depth_frame = cv2.cvtColor(depth_frame, cv2.COLOR_GRAY2BGR)
                    
                h, w, ch = depth_frame.shape
                bytes_per_line = ch * w

                qimg = QImage(
                    depth_frame.data,
                    w,
                    h,
                    bytes_per_line,
                    QImage.Format_BGR888
                )

                scaled_depth = qimg.scaled(
                    box_w,
                    box_h,
                    Qt.KeepAspectRatio,
                    Qt.SmoothTransformation
                )

                painter.drawImage(box_x, box_y + 20, scaled_depth)
            else:
                painter.drawText(
                    box_x,
                    box_y,
                    box_w,
                    box_h,
                    Qt.AlignCenter,
                    "NO DEPTH"
                )
                
            if getattr(self.main_window, "recording_video", False) and frame is not None:
                resized = cv2.resize(frame, (640, 480))
                self.main_window.video_writer.write(resized)
            
            arduino = data.get("arduino", {}) if self.client.connected else {}
            
            if getattr(self.main_window, "hud_enabled", True):
            
                # ---- Camera Info (Top Center) ----
                camera = data.get("camera", {})

                depth_cam = camera.get("depth_m")
                fps = camera.get("fps")

                painter.setPen(QColor(0,255,0))
                painter.setFont(QFont("Courier", 18))

                lines = []

                if depth_cam is not None:
                    lines.append(f"Distance: {depth_cam:.2f} m")

                if fps is not None:
                    lines.append(f"FPS: {fps:.1f}")

                for i, line in enumerate(lines):
                    painter.drawText(
                        0,
                        30 + i * 25,
                        width,
                        30,
                        Qt.AlignCenter,
                        line
                    )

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
            
                painter.drawText(20, y, f"Lights: {'ON' if getattr(self.main_window, 'lights_on', False) else 'OFF'}")
                y += 25

                # ---- Motor Visualization (Bottom Right) ----
                motors = data.get("pi", {}).get("motors", None)
            
                if isinstance(motors, dict) and "large" in motors and "small" in motors:
                    self.main_window.last_motors = motors
                else:
                    motors = self.main_window.last_motors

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
                            QColor(0,255,0)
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
        
                modes = getattr(self.main_window, "modes", ["MANUAL"])
                current = getattr(self.main_window, "current_mode", 0)

                x_start = width - 300
                y_start = 40
                
                mode_sensitivity = {
                    "MANUAL": 1.0,
                    "STABILIZE": 0.8,
                    "ANGLE HOLD": 0.7,
                    "INSPECTION": 0.4
                }

                for i, mode in enumerate(modes):
                    rect_x = x_start
                    rect_y = y_start + i * 40
                    
                    sens = mode_sensitivity.get(mode, 1.0)
                    
                    if i == current:
                        painter.setPen(QColor(0,255,0))
                    else:
                        painter.setPen(QColor(0,150,0))

                    if mode == "ANGLE HOLD":
                        display_text = f"{mode} - {int(self.main_window.target_angle)}° ({int(sens*100)}%)"
                    else:
                        display_text = f"{mode} ({int(sens*100)}%)"

                    if i == current:
                        painter.setBrush(Qt.NoBrush)
                        painter.drawRect(rect_x, rect_y, 240, 30)

                    painter.drawText(rect_x + 10, rect_y + 20, display_text)
            
            if hasattr(self.main_window, "message_time") and time.time() - self.main_window.message_time < 2:
                painter.setPen(QColor(0,255,0))
                painter.setFont(QFont("Courier", 20))

                painter.drawText(
                    0, 20, width, 40,
                    Qt.AlignCenter,
                    self.main_window.message
                )
                
            if getattr(self.main_window, "recording_video", False):
                elapsed = int(time.time() - self.main_window.video_start_time)
                time_str = format_time(elapsed)

                painter.drawText(
                    0, 60, width, 40,
                    Qt.AlignCenter,
                    f"RECORDING {time_str}"
                )
                
            if getattr(self.main_window, "data_logging", False):
                elapsed = int(time.time() - self.main_window.data_start_time)
                time_str = format_time(elapsed)

                painter.drawText(
                    0, 100, width, 40,
                    Qt.AlignCenter,
                    f"LOGGING {time_str}"
                )
            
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
        
        self.controller = PS5Controller()
        
        self.control_timer = QTimer()
        self.control_timer.timeout.connect(self.control_loop)
        self.control_timer.start(20)  # 50 Hz
        
        # ---------------- UI STATE ----------------

        self.hud_enabled = True
        self.lights_on = False

        self.current_mode = 0
        self.modes = ["MANUAL", "ANGLE HOLD", "STABILIZE", "INSPECTION"]
        self.target_angle = 0.0

        self.recording_video = False
        self.video_writer = None
        self.video_start_time = 0

        self.data_logging = False
        self.data_log = []
        self.data_start_time = 0

        self.message = ""
        self.message_time = 0
        
        self.prev_buttons = {}
        self.prev_dpad = {}
        
        self.connecting = False
        
    def try_connect(self):
        if not self.client.connected and not self.connecting:
            self.connecting = True

            def connect_task():
                self.client.connect()
                self.connecting = False

            threading.Thread(target=connect_task, daemon=True).start()

        if self.client.connected and not self.video_client.connected:
            threading.Thread(target=self.video_client.connect, daemon=True).start()
            
    def control_loop(self):
        try:
            self.controller.poll()
            
            axes = self.controller.get_axes()
            buttons = self.controller.get_button_presses()
            dpad = self.controller.get_hat_presses()
            
            if self.modes[self.current_mode] == "ANGLE HOLD":
                if dpad.get("up") and not self.prev_dpad.get("up"):
                    self.target_angle += 2
                if dpad.get("down") and not self.prev_dpad.get("down"):
                    self.target_angle -= 2
                    
            self.target_angle = max(-50, min(50, self.target_angle))
            
            imu_reset = False
            if dpad.get("right") and not self.prev_dpad.get("right"):
                imu_reset = True
                
                self.message = "IMU RESET"
                self.message_time = time.time()
            
            if buttons.get("circle") and not self.prev_buttons.get("circle"):
                self.current_mode = (self.current_mode + 1) % len(self.modes)
                
                self.message = f"MODE: {self.modes[self.current_mode]}"
                self.message_time = time.time()
                
            if buttons.get("cross") and not self.prev_buttons.get("cross"):
                self.lights_on = not self.lights_on
            
            if buttons.get("triangle") and not self.prev_buttons.get("triangle"):
                self.hud_enabled = not self.hud_enabled
                
                
            if buttons.get("r1") and not self.prev_buttons.get("r1"):
                frame = self.display.last_valid_frame
                if frame is None:
                    pixmap = self.display.grab()
                    qimg = pixmap.toImage().convertToFormat(QImage.Format_BGR888)
                    ptr = qimg.bits()
                    arr = np.frombuffer(ptr, dtype=np.uint8).reshape(qimg.height(), qimg.width(), 3)
                    frame = arr.copy()
                    self.message = "Picture Saved"
                    self.message_time = time.time()
                if frame is not None:
                    filename = os.path.join(PICTURES_DIR, f"{int(time.time())}.jpg")
                    cv2.imwrite(filename, frame)
                    self.message = "Picture Saved"
                    self.message_time = time.time()
                    
            if buttons.get("l1") and not self.prev_buttons.get("l1"):
                if not self.recording_video:
                    filename = os.path.join(VIDEO_DIR, f"{int(time.time())}.avi")
                    self.video_writer = cv2.VideoWriter(
                        filename,
                        cv2.VideoWriter_fourcc(*'MJPG'),
                        20,
                        (640, 480)
                    )
                    self.recording_video = True
                    self.video_start_time = time.time()
                else:
                    self.recording_video = False
                    if self.video_writer:
                        self.video_writer.release()
                        self.video_writer = None

                    self.message = "Video Saved"
                    self.message_time = time.time()
                    
            if dpad.get("left") and not self.prev_dpad.get("left"):
                if not self.data_logging:
                    self.data_logging = True
                    self.data_log = []
                    self.data_start_time = time.time()
                else:
                    self.data_logging = False

                    filename = os.path.join(SENSOR_DIR, f"{int(time.time())}.csv")

                    import csv
                    with open(filename, "w", newline="") as f:
                        if self.data_log:
                            writer = csv.DictWriter(f, fieldnames=self.data_log[0].keys())
                            writer.writeheader()
                            writer.writerows(self.data_log)

                    self.message = "Data Saved"
                    self.message_time = time.time()

            # -------- INPUT PACKET --------
            
            mode = self.modes[self.current_mode]
            
            if mode == "MANUAL":
                inputs = {
                    "forward": axes.get("forward", 0),
                    "yaw": axes.get("yaw", 0),
                    "vertical": axes.get("vertical", 0),
                    "strafe": axes.get("strafe", 0)
                }
            
            else:
                inputs = {
                    "forward": axes.get("forward", 0),
                    "yaw": axes.get("yaw", 0),
                    "vertical": axes.get("vertical", 0),
                    "strafe": axes.get("strafe", 0)
                }

            actions = {
                "lights": self.lights_on,
                "imu_reset": imu_reset,
            }
            
            if mode == "ANGLE HOLD":
                actions["target_angle"] = self.target_angle
                
            timestamp = time.time()
            
            if not hasattr(self, "cmd_id"):
                self.cmd_id = 0
            
            self.cmd_id += 1

            packet = {
                "id": self.cmd_id,
                "mode": self.modes[self.current_mode],
                "inputs": inputs,
                "actions": actions,
                "timestamp": timestamp
            }
            
            self.client.send_control(packet)
            
            self.prev_buttons = buttons.copy()
            self.prev_dpad = dpad.copy()

        except Exception as e:
            print("[UI] Control error:", e)
            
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
