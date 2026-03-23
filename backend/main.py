import threading
import time
import socket
import json
import platform
import base64
import cv2
import glob

from subspectra.control.arduino import ArduinoSerial
from subspectra.sensors.telemetry import TelemetryManager
from subspectra.control.control_system import ControlSystem
from subspectra.control.ps5_controller import PS5Controller
from subspectra.camera.oakd import OakDCamera

RUNNING_ON_PI = platform.system() == "Linux"
RUNNING = True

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
        self.latest_command = {}

    def start(self):
        t = threading.Thread(target=self._server_loop, daemon=True)
        t.start()

    def _server_loop(self):
        """Accept connections."""
        self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        
        while True:
            try:
                self.server_socket.bind((HOST, PORT))
                break
            except OSError:
                print("[Network] Port in use, retrying in 1s...")
                time.sleep(1)
        
        self.server_socket.listen(1)
        self.server_socket.settimeout(1.0)

        print(f"[Network] Listening on {HOST}:{PORT}")

        while RUNNING:
            try:
                conn, addr = self.server_socket.accept()
            except socket.timeout:
                continue
            except OSError:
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
                
                try:
                    conn.close()
                except:
                    pass
                    
                with self.lock:
                    self.client_conn = None
                    self.client_addr = None

    def _client_loop(self, conn):
        buffer = ""

        while RUNNING:
            try:
                conn.settimeout(1.0)

                try:
                    data = conn.recv(4096)
                    if not data:
                        raise ConnectionError("Client disconnected")
                except socket.timeout:
                    continue

                buffer += data.decode("utf-8")

                while "\n" in buffer:
                    line, buffer = buffer.split("\n", 1)

                    try:
                        msg = json.loads(line.strip())

                        if msg.get("type") == "control":
                            with self.lock:
                                self.latest_command = msg.get("data", {})

                        elif "motors" in msg and self.arduino_serial:
                            self.arduino_serial.send_command(msg)
                            self.arduino_serial.flush_command()

                    except json.JSONDecodeError:
                        print("[Network] Bad JSON packet")

            except Exception as e:
                print(f"[Network] Client loop error: {e}")
                break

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
        if self.client_conn:
            try:
                self.client_conn.close()
            except:
                pass

        if self.server_socket:
            try:
                self.server_socket.close()
            except:
                pass
                
def find_arduino_port():
    ports = glob.glob('/dev/ttyACM*') + glob.glob('/dev/ttyUSB*')
    return ports[0] if ports else None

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
        
        while True:
            try:
                self.server_socket.bind((HOST, VIDEO_PORT))
                break
            except OSError:
                print("[Video] Port in use, retrying...")
                time.sleep(1)
                
        self.server_socket.listen(1)
        self.server_socket.settimeout(1.0)

        print(f"[Video] Listening on {HOST}:{VIDEO_PORT}")

        while RUNNING:
            try:
                conn, addr = self.server_socket.accept()
                print(f"[Video] Client connected {addr}")
            except socket.timeout:
                continue
            except OSError:
                break

            with self.lock:
                self.client_conn = conn

            try:
                self._video_loop(conn)
            except Exception as e:
                print(f"[Video] Stream error: {e}")
            finally:
                print("[Video] Client disconnected")
                if self.camera:
                    self.camera.frame = None
                
                try:
                    conn.close()
                except:
                    pass
                    
                with self.lock:
                    self.client_conn = None

    def _video_loop(self, conn):
        conn.settimeout(1.0)
        while RUNNING:
            frame = self.camera.get_frame()

            if frame is None:
                time.sleep(0.01)
                continue

            try:
                _, buffer = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
                data = buffer.tobytes()

                size = len(data).to_bytes(4, byteorder="big")
                
                try:
                    conn.sendall(size + data)
                except Exception as e:
                    print("[Video] Send failed:", e)
                    break

            except Exception:
                break
                
    def shutdown(self):
        if self.client_conn:
            try:
                self.client_conn.close()
            except:
                pass

        if self.server_socket:
            try:
                self.server_socket.close()
            except:
                pass
                
def control_loop(network_handler, telemetry_manager, control_system, arduino_serial):
    interval = 0.02  # 50 Hz

    while RUNNING:
        with network_handler.lock:
            cmd = dict(network_handler.latest_command)

        motors = cmd.get("motors", {
            "large": [0,0,0,0],
            "small": [0,0,0,0]
        })

        actions = cmd.get("actions", {})
        
        if not cmd:
            motors = {
                "large": [0,0,0,0],
                "small": [0,0,0,0]
            }

        # ---------------- ACTION HANDLING ----------------

        # ---------------- ACTION HANDLING ----------------

        control_state = {
            "angle_hold": control_system.angle_hold_enabled,
            "stabilize": control_system.stabilize_enabled
        }

        # Angle Hold Toggle
        if actions.get("angle_hold_toggle"):
            if not getattr(control_system, "_angle_hold_pressed", False):
                control_system.angle_hold_enabled = not control_system.angle_hold_enabled
            control_system._angle_hold_pressed = True
        else:
            control_system._angle_hold_pressed = False

        # Stabilize Toggle
        if actions.get("stabilize_toggle"):
            if not getattr(control_system, "_stabilize_pressed", False):
                control_system.stabilize_enabled = not control_system.stabilize_enabled
            control_system._stabilize_pressed = True
        else:
            control_system._stabilize_pressed = False

        # IMU Reset
        if actions.get("imu_reset"):
            if not getattr(control_system, "_imu_reset_pressed", False):
                control_system.target_roll = 0
                control_system.target_pitch = 0
                control_system.roll_pid.reset()
                control_system.pitch_pid.reset()
            control_system._imu_reset_pressed = True
        else:
            control_system._imu_reset_pressed = False

        # Update state AFTER changes
        control_state["angle_hold"] = control_system.angle_hold_enabled
        control_state["stabilize"] = control_system.stabilize_enabled

        telemetry_manager.update_pi_sensors({
            "control": control_state
        })
            

        # ---------------- SENSOR DATA ----------------

        pi_data = telemetry_manager.pi_sensor_data
        orientation = pi_data.get("orientation", {})

        roll = orientation.get("roll", 0)
        pitch = orientation.get("pitch", 0)

        # ---------------- PID (example) ----------------

        if control_system.angle_hold_enabled:
            roll_correction = control_system.roll_pid.compute(
                control_system.target_roll, roll
            )
            pitch_correction = control_system.pitch_pid.compute(
                control_system.target_pitch, pitch
            )

            # Apply to vertical motors (example mapping)
            motors["small"][0] += pitch_correction
            motors["small"][1] += pitch_correction
            motors["small"][2] -= pitch_correction
            motors["small"][3] -= pitch_correction

        # ---------------- CLAMP ----------------

        motors["large"] = [max(-1, min(1, x)) for x in motors["large"]]
        motors["small"] = [max(-1, min(1, x)) for x in motors["small"]]

        # ---------------- SEND TO ARDUINO ----------------

        if arduino_serial:
            arduino_serial.send_command({"motors": motors})
            arduino_serial.flush_command()

        # ---------------- FEEDBACK TO UI ----------------

        telemetry_manager.update_pi_sensors({
            "motors": motors
        })

        time.sleep(interval)

def telemetry_send_loop(network_handler, telemetry_manager, camera):
    """
    Build telemetry packet and send to Mac at fixed rate.
    """
    interval = 1.0 / TELEMETRY_HZ
    while RUNNING:
        pkt = telemetry_manager.build_telemetry_packet()
        pkt_json = telemetry_manager.to_json(pkt)
        network_handler.send_telemetry(pkt_json)
        time.sleep(interval)
        
def main():
    global RUNNING
    # Setup Arduino connection
    if RUNNING_ON_PI:
        port = find_arduino_port()
        
        if port:
            print(f"[Arduino] Found on {port}")
            arduino_serial = ArduinoSerial(port=port, baudrate=115200)
            
            try:
                arduino_serial.start()
            except Exception as e:
                print(f"[Arduino] Failed to start: {e}")
                arduino_serial = None
        else:
            print("[Arduino] No device found")
            arduino_serial = None
    else:
        print("[Dev] Running in simulation mode (Mac)")
        arduino_serial = None
    
    camera = None
    video_server = None
    
    if RUNNING_ON_PI:
        camera = OakDCamera()
        camera.start()
        
        video_server = VideoServer(camera)
        video_server.start()
        
    # Playstation Controller
    controller = None

    # Telemetry manager
    telemetry_manager = TelemetryManager(arduino_serial, camera)
    if RUNNING_ON_PI:
        telemetry_manager.start_sensor_thread()
        
    # Control system
    control_system = ControlSystem()

    # Network
    network_handler = NetworkHandler(arduino_serial, telemetry_manager)
    network_handler.start()
    
    # Start control loop
    t_ctrl = threading.Thread(
        target=control_loop,
        args=(network_handler, telemetry_manager, control_system, arduino_serial),
        daemon=True
    )
    t_ctrl.start()

    # Start telemetry send loop
    t_tel = threading.Thread(
        target=telemetry_send_loop, args=(network_handler, telemetry_manager, camera), daemon=True
    )
    t_tel.start()

    print("[Main] System running. Ctrl+C to exit.")
    try:
        while RUNNING:
            time.sleep(0.01)
    except KeyboardInterrupt:
        print("[Main] Shutting down.")
        RUNNING = False
        
        time.sleep(0.5)
        
        if arduino_serial:
            arduino_serial.disconnect()
            
        network_handler.shutdown()

        if video_server:
            video_server.shutdown()

        time.sleep(0.5)  # give OS time to release ports
        
        telemetry_manager.stop_sensor_thread()
        
        if camera:
            try:
                camera.stop()
            except:
                pass

if __name__ == "__main__":
    main()
