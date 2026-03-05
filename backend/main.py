import threading
import time
import socket
import json
import platform
import base64
import cv2

from subspectra.control.arduino import ArduinoSerial
from subspectra.sensors.telemetry import TelemetryManager
from subspectra.control.control_system import ControlSystem
from subspectra.control.ps5_controller import PS5Controller
from subspectra.camera.oakd import OakDCamera

RUNNING_ON_PI = platform.system() == "Linux"

# ------------------ Configuration ------------------ #
TELEMETRY_HZ = 15.0
COMMAND_LOOP_HZ = 15.0
HOST = "0.0.0.0"    # listen on all interfaces
PORT = 5055         # same as earlier testing
VIDEO_PORT = 5056

# Motor command limits
# Expect motors list length == 8, values in [-1.0, 1.0]
#   -1.0 = full reverse, 0 = stop, +1.0 = full forward
# Adjust mapping to actual thrusters in Arduino code
NUM_THRUSTERS = 8

# --------------------------------------------------- #

class NetworkHandler:
    """
    Simple TCP server that accepts one client at a time.
    Receives JSON command packets from Mac UI,
    forwards them to ArduinoSerial via buffer.
    Sends telemetry JSON back to client.
    """
    def __init__(self, arduino_serial, telemetry_manager):
        self.arduino_serial = arduino_serial
        self.telemetry_manager = telemetry_manager
        self.client_conn = None
        self.client_addr = None
        self.server_socket = None
        self.lock = threading.Lock()  # to protect client_conn and send

    def start(self):
        t = threading.Thread(target=self._server_loop, daemon=True)
        t.start()

    def _server_loop(self):
        """Accept connections."""
        self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

        self.server_socket.bind((HOST, PORT))
        self.server_socket.listen(1)

        print(f"[Network] Listening on {HOST}:{PORT}")

        while True:
            try:
                conn, addr = self.server_socket.accept()
            except OSError:
                # Socket was closed
                break

            print(f"[Network] Connected by {addr}")

            with self.lock:
                self.client_conn = conn
                self.client_addr = addr

            try:
                self._client_loop(conn)
            except Exception as e:
                print(f"[Network] Client error: {e}")
            finally:
                print(f"[Network] Disconnected {addr}")
                with self.lock:
                    self.client_conn = None
                    self.client_addr = None

    def _client_loop(self, conn):
        """Receive commands and optionally send telemetry."""
        conn.settimeout(0.1)
        while True:
            try:
                data = conn.recv(4096)
                if not data:
                    break
                # Parse JSON command from Mac
                try:
                    cmd = json.loads(data.decode('utf-8').strip())
                    # Expect top-level "command" or direct motor list
                    # Example: {"motors":[...]}
                    if "motors" in cmd:
                        # buffer command
                        self.arduino_serial.send_command(cmd)
                except json.JSONDecodeError as e:
                    print(f"[Network] Bad JSON command: {e}")
            except socket.timeout:
                # No incoming data, continue
                pass
            except Exception as e:
                print(f"[Network] Recv error: {e}")
                break

            time.sleep(0.001)

    def send_telemetry(self, pkt_json):
        """Send telemetry JSON to connected client if any."""
        with self.lock:
            if not self.client_conn:
                return
            try:
                # Append newline or delimiter for client to detect end-of-packet
                self.client_conn.sendall((pkt_json + "\n").encode('utf-8'))
            except Exception as e:
                print(f"[Network] Send error: {e}")
                # On error, drop client
                self.client_conn.close()
                self.client_conn = None
                self.client_addr = None
                
    def shutdown(self):
        if self.server_socket:
            try:
                self.server_socket.close()
            except:
                pass

class VideoServer:
    """
    Streams JPEG frames to a single client over TCP.
    """

    def __init__(self, camera):
        self.camera = camera
        self.server_socket = None
        self.client_conn = None
        self.lock = threading.Lock()

    def start(self):
        t = threading.Thread(target=self._server_loop, daemon=True)
        t.start()

    def _server_loop(self):
        self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

        self.server_socket.bind((HOST, VIDEO_PORT))
        self.server_socket.listen(1)

        print(f"[Video] Listening on {HOST}:{VIDEO_PORT}")

        while True:
            conn, addr = self.server_socket.accept()
            print(f"[Video] Client connected {addr}")

            with self.lock:
                self.client_conn = conn

            try:
                self._video_loop(conn)
            except Exception as e:
                print(f"[Video] Stream error: {e}")
            finally:
                print("[Video] Client disconnected")
                with self.lock:
                    self.client_conn = None

    def _video_loop(self, conn):
        while True:
            frame = self.camera.get_frame()

            if frame is None:
                time.sleep(0.01)
                continue

            try:
                _, buffer = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
                data = buffer.tobytes()

                size = len(data).to_bytes(4, byteorder="big")

                conn.sendall(size + data)

            except Exception:
                break


def telemetry_send_loop(network_handler, telemetry_manager, camera):
    """
    Build telemetry packet and send to Mac at fixed rate.
    """
    interval = 1.0 / TELEMETRY_HZ
    while True:
        pkt = telemetry_manager.build_telemetry_packet()
        pkt_json = telemetry_manager.to_json(pkt)
        network_handler.send_telemetry(pkt_json)
        time.sleep(interval)
        
        
def control_loop(arduino_serial, telemetry_manager, control_system, controller):
    interval = 0.02  # 50 Hz control rate
    
    sim_roll = 15.0   # start tilted 15 degrees
    sim_pitch = -10.0
    sim_depth = 0.0

    while True:
        imu_data = {
            "roll": sim_roll,
            "pitch": sim_pitch
        }
        depth = sim_depth

        pilot_input = controller.get_axes()
        button_events = controller.get_button_presses()
        hat_events = controller.get_hat_presses()
        
        # Circle - Angle Hold
        if button_events["circle"]:
            control_system.angle_hold_enabled = not control_system.angle_hold_enabled
            print("Angle hold:", control_system.angle_hold_enabled)
            
        # X - Vertical Stablize
        if button_events["cross"]:
            control_system.stabilize_enabled = not control_system.stabilize_enabled
            print("Stabilize:", control_system.stabilize_enabled)
        
        # Triangle - IMU Reset
        if button_events["triangle"]:
            control_system.target_roll = 0.0
            control_system.target_pitch = 0.0
            control_system.roll_pid.reset()
            control_system.pitch_pid.reset()
            print("IMU targets reset")
            
        # If Angle Hold - Angle Adjust
        if control_system.angle_hold_enabled:
            if hat_events["up"]:
                control_system.target_pitch += 2.0
                print("Pitch target:", control_system.target_pitch)

            if hat_events["down"]:
                control_system.target_pitch -= 2.0
                print("Pitch target:", control_system.target_pitch)

        motors = control_system.update(imu_data, depth, pilot_input)
        
        telemetry_manager.update_pi_sensors({
            "motors": motors
        })
        
        small = motors["small"]

        # crude physics model:
        # front motors affect pitch
        # left/right motors affect roll

        pitch_effect = (small[0] + small[1] - small[2] - small[3]) * 2.0
        roll_effect  = (small[1] + small[3] - small[0] - small[2]) * 2.0
        depth_effect = sum(small) * 0.5

        sim_pitch += pitch_effect * 0.02
        sim_roll  += roll_effect * 0.02
        sim_depth += depth_effect * 0.02

        # natural damping
        sim_pitch *= 0.98
        sim_roll  *= 0.98
        
        telemetry_manager.update_pi_sensors({
            "orientation": {
                "roll": sim_roll,
                "pitch": sim_pitch,
                "yaw": 0.0
            }
        })

        if arduino_serial:
            arduino_serial.send_command(motors)
            arduino_serial.flush_command()

        time.sleep(interval)


def main():
    # Setup Arduino connection
    if RUNNING_ON_PI:
        arduino_serial = ArduinoSerial(port="/dev/ttyACM0", baudrate=115200)
        try:
            arduino_serial.start()
        except Exception as e:
            print(f"[Dev] Arduino failed: {e}")
            arduino_serial = None
    else:
        print("[Dev] Running in simulation mode (Mac)")
        arduino_serial = None

    # Telemetry manager
    telemetry_manager = TelemetryManager(arduino_serial)
    telemetry_manager.start_sensor_thread()
    
    camera = OakDCamera()
    camera.start()
    
    video_server = VideoServer(camera)
    video_server.start()
    
    # Control manager
    control_system = ControlSystem()
    
    # Playstation Controller
    controller = PS5Controller()

    # Network
    network_handler = NetworkHandler(arduino_serial, telemetry_manager)
    network_handler.start()

    # Start telemetry send loop
    t_tel = threading.Thread(
        target=telemetry_send_loop, args=(network_handler, telemetry_manager, camera), daemon=True
    )
    t_tel.start()
    
    # Start control loop
    t_control = threading.Thread(
        target=control_loop,
        args=(arduino_serial, telemetry_manager, control_system, controller),
        daemon=True
    )
    t_control.start()

    print("[Main] System running. Ctrl+C to exit.")
    try:
        while True:
            controller.poll()
            time.sleep(0.01)
    except KeyboardInterrupt:
        print("[Main] Shutting down.")
        if arduino_serial:
            arduino_serial.disconnect()
        network_handler.shutdown()

if __name__ == "__main__":
    main()
