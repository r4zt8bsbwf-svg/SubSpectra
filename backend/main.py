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

    def start(self):
        t = threading.Thread(target=self._server_loop, daemon=True)
        t.start()

    def _server_loop(self):
        """Accept connections."""
        self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

        self.server_socket.bind((HOST, PORT))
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
                data = conn.recv(4096)
                if not data:
                    break

                buffer += data.decode("utf-8")

                while "\n" in buffer:
                    line, buffer = buffer.split("\n", 1)

                    try:
                        msg = json.loads(line.strip())

                        # ---- NEW CONTROL HANDLING ----
                        if msg.get("type") == "control":
                            control_data = msg.get("data", {})

                            # Send directly to Arduino
                            if self.arduino_serial:
                                self.arduino_serial.send_command(control_data)
                                self.arduino_serial.flush_command()

                        # ---- LEGACY SUPPORT (optional) ----
                        elif "motors" in msg and self.arduino_serial:
                            self.arduino_serial.send_command(msg)
                            self.arduino_serial.flush_command()

                    except json.JSONDecodeError:
                        print("[Network] Bad JSON packet")

            except socket.timeout:
                pass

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
                
                try:
                    conn.close()
                except:
                    pass
                    
                with self.lock:
                    self.client_conn = None

    def _video_loop(self, conn):
        while RUNNING:
            conn.settimeout(1.0)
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
                except:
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
        
        
def control_loop(arduino_serial, telemetry_manager, control_system, controller):
    interval = 0.02
    next_time = time.time()
    next_time += time.time()  # 50 Hz control rate
    
    sim_roll = 15.0   # start tilted 15 degrees
    sim_pitch = -10.0
    sim_depth = 0.0

    while RUNNING:
        pi_data = telemetry_manager.pi_sensor_data
        imu_data = pi_data.get("orientation", {
            "roll": sim_roll,
            "pitch": sim_pitch
        })
        depth = sim_depth

        pilot_input = {}
        button_events = {}
        hat_events = {}
        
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
        
        if not RUNNING_ON_PI:
            telemetry_manager.update_pi_sensors({
                "orientation": {
                    "roll": sim_roll,
                    "pitch": sim_pitch,
                    "yaw": 0.0
                }
            })

        if arduino_serial:
            arduino_serial.send_command({
                "motors": motors
            })
            arduino_serial.flush_command()

        next_time += interval
        sleep_time = next_time - time.time()
        if sleep_time > 0:
            time.sleep(sleep_time)


def main():
    global RUNNING
    # Setup Arduino connection
    if RUNNING_ON_PI:
        arduino_serial = ArduinoSerial(port="/dev/ttyACM1", baudrate=115200)
        try:
            arduino_serial.start()
        except Exception as e:
            print(f"[Dev] Arduino failed: {e}")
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

    # Telemetry manager
    telemetry_manager = TelemetryManager(arduino_serial, camera)
    if RUNNING_ON_PI:
        telemetry_manager.start_sensor_thread()
    
    # Control manager
    control_system = ControlSystem()
    
    # Playstation Controller
    controller = None

    # Network
    network_handler = NetworkHandler(arduino_serial, telemetry_manager)
    network_handler.start()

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
        telemetry_manager.stop_sensor_thread()
        
        if video_server:
            video_server.shutdown()
        
        if camera:
            try:
                camera.stop()
            except:
                pass

if __name__ == "__main__":
    main()
