import glob
import json
import platform
import queue
import signal
import socket
import struct
import sys
import threading
import time
import csv

from subspectra.control.arduino import ArduinoSerial
from subspectra.control.control_system import ControlSystem
from subspectra.sensors.telemetry import TelemetryManager
from subspectra.camera.oakd import OakDCamera

# ----------------------------------------------------------------- config ---

HOST        = "0.0.0.0"
PORT        = 5055
VIDEO_PORT  = 5056

TELEMETRY_HZ      = 20          # Hz — telemetry pushes to UI
CONTROL_HZ        = 50          # Hz — pilot input processing
ARDUINO_FLUSH_HZ  = 50          # Hz — serial writes to Arduino

CONTROL_TIMEOUT   = 0.5         # seconds — zero motors if UI goes silent

RUNNING_ON_PI = platform.system() == "Linux"

# Sensitivity per mode — scales pilot inputs before mixing
MODE_SENSITIVITY = {
    "MANUAL":     1.0,
    "STABILIZE":  0.8,
    "ANGLE HOLD": 0.7,
    "INSPECTION": 0.4,
}

# Global stop flag — set to False to shut down all threads cleanly
RUNNING = True

# Shared lock for camera state dict
camera_lock = threading.Lock()


# =============================================================================
#  Helpers
# =============================================================================

def find_arduino_port():
    """Return the first available ACM/USB serial port, or None."""
    ports = glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")
    return ports[0] if ports else None


def normalize_angle(angle):
    """Wrap angle to [-180, 180]."""
    while angle >  180: angle -= 360
    while angle < -180: angle += 360
    return angle


def deadband(val, dz=0.08):
    """FIX: Applied to all modes. Eliminates joystick drift near zero."""
    return 0.0 if abs(val) < dz else val


def zero_motors(arduino):
    """Send a full-stop packet to the Arduino immediately."""
    if arduino and arduino.connected:
        stop = {
            "motors": {
                "large": [0.0, 0.0, 0.0, 0.0],
                "small": [0.0, 0.0, 0.0, 0.0],
            },
            "actions": {"lights": False}
        }
        arduino.send_command(stop)
        arduino.flush_command()


# =============================================================================
#  Network — UI telemetry / control server
# =============================================================================

class NetworkHandler:
    """
    Single-client TCP server.
    - Receives JSON control packets from the topside UI.
    - Pushes telemetry JSON to the topside UI via a bounded send queue
      so the sender never blocks the control loop.
    """

    def __init__(self):
        self.lock           = threading.Lock()
        self.client_conn    = None
        self.server_socket  = None
        
        self.latency_log = []
        
        self.arduino_rtt = {}

        # Latest parsed control command from UI
        self.latest_command   = {}
        self.last_command_ts  = 0.0   # FIX: watchdog timestamp

        # FIX: Bounded queue + one persistent sender thread replaces
        # calling sendall() inside the control loop lock, which stalled
        # when the socket was slow.
        self._send_queue = queue.Queue(maxsize=4)
        threading.Thread(target=self._sender_loop, daemon=True).start()
        
    def save_latency_log(self):
        filename = f"latency_log_{int(time.time())}.csv"

        with open(filename, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=[
                "id", "mode", "forward", "yaw", "vertical", "strafe", "ui_send_time", "pi_receive_time",  "pi_to_arduino_time", "arduino_return_time", "ui_to_pi_latency_ms", "pi_processing_delay_ms", "arduino_round_trip_ms"
            ])
            writer.writeheader()
            
            for entry in self.latency_log:

                if entry["pi_to_arduino_time"] is not None:
                    ui_to_pi = (entry["pi_receive_time"] - entry["ui_send_time"]) * 1000
                    pi_proc  = (entry["pi_to_arduino_time"] - entry["pi_receive_time"]) * 1000

                else:
                    ui_to_pi = None
                    pi_proc  = None
                    
                arduino_return = entry.get("arduino_return_time")

                    if arduino_return and entry["pi_to_arduino_time"]:
                        arduino_rtt = (arduino_return - entry["pi_to_arduino_time"]) * 1000

                    else:
                        arduino_rtt = None

                writer.writerow({
                    "id": entry["id"],
                    "mode": entry.get("mode"),
                    "forward": entry.get("forward"),
                    "yaw": entry.get("yaw"),
                    "vertical": entry.get("vertical"),
                    "strafe": entry.get("strafe"),
                    "ui_send_time": entry["ui_send_time"],
                    "pi_receive_time": entry["pi_receive_time"],
                    "pi_to_arduino_time": entry["pi_to_arduino_time"],
                    "arduino_return_time": arduino_return,
                    "ui_to_pi_latency_ms": ui_to_pi,
                    "pi_processing_delay_ms": pi_proc,
                    "arduino_round_trip_ms": arduino_rtt
                })

        print(f"[Network] Latency log saved to {filename}")
        
    def mark_arduino_send(self, cmd_id, send_time):
        for entry in reversed(self.latency_log):
            if entry["id"] == cmd_id:
                entry["pi_to_arduino_time"] = send_time
                break

    # ------------------------------------------------------------------
    #  Server lifecycle
    # ------------------------------------------------------------------

    def start(self):
        threading.Thread(target=self._server_loop, daemon=True).start()

    def _server_loop(self):
        self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

        while RUNNING:
            try:
                self.server_socket.bind((HOST, PORT))
                break
            except OSError:
                print("[Network] Port in use, retrying in 2s...")
                time.sleep(2)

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

            print(f"[Network] UI connected from {addr}")

            with self.lock:
                self.client_conn = conn

            try:
                self._client_loop(conn)
            except Exception as e:
                print(f"[Network] Client error: {e}")
            finally:
                print(f"[Network] UI disconnected from {addr}")
                try:
                    conn.close()
                except Exception:
                    pass
                with self.lock:
                    self.client_conn = None

    def _client_loop(self, conn):
        """Read newline-delimited JSON control packets from the UI."""
        buffer = ""
        conn.settimeout(1.0)

        while RUNNING:
            try:
                data = conn.recv(4096)
                if not data:
                    raise ConnectionError("UI disconnected")

                buffer += data.decode("utf-8", errors="ignore")

                while "\n" in buffer:
                    line, buffer = buffer.split("\n", 1)
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        msg = json.loads(line)
                        if msg.get("type") == "control":
                            data = msg.get("data", {})
                            
                            recv_time = time.time()
                            send_time = data.get("timestamp", None)
                            cmd_id = data.get("id", None)
                            
                            if send_time is not None:
                                latency_ms = (recv_time - send_time) * 1000
                                
                                print(f"[PI RECEIVE] id={cmd_id} latency={latency_ms:.2f} ms")
                                
                                inputs = data.get("inputs", {})
                                mode = data.get("mode", "UNKNOWN")
                                
                                self.latency_log.append({
                                    "id": cmd_id,
                                    "ui_send_time": send_time,
                                    "pi_receive_time": recv_time,
                                    "pi_to_arduino_time": None,
                                    
                                    "mode": mode,
                                    "forward": inputs.get("forward", 0),
                                    "yaw": inputs.get("yaw", 0),
                                    "vertical": inputs.get("vertical", 0),
                                    "strafe": inputs.get("strafe", 0)
                                })
                                
                            with self.lock:
                                self.latest_command = data
                                self.last_command_ts = recv_time
                                
                    except json.JSONDecodeError:
                        print("[Network] Bad JSON from UI, skipping line")

            except socket.timeout:
                continue
            except Exception as e:
                print(f"[Network] Receive error: {e}")
                break

    # ------------------------------------------------------------------
    #  Telemetry sender
    # ------------------------------------------------------------------

    def send_telemetry(self, pkt_json: str):
        """
        Non-blocking enqueue. If the queue is full (UI is slow), the
        oldest packet is dropped — we always want the freshest data.
        """
        try:
            self._send_queue.put_nowait(pkt_json)
        except queue.Full:
            try:
                self._send_queue.get_nowait()   # drop oldest
            except queue.Empty:
                pass
            try:
                self._send_queue.put_nowait(pkt_json)
            except queue.Full:
                pass

    def _sender_loop(self):
        """
        FIX: One persistent sender thread — no per-packet thread spawning.
        Drains the send queue and writes to the socket.
        """
        while RUNNING:
            try:
                pkt_json = self._send_queue.get(timeout=0.5)
            except queue.Empty:
                continue

            with self.lock:
                conn = self.client_conn

            if conn is None:
                continue

            try:
                conn.sendall((pkt_json + "\n").encode("utf-8"))
            except Exception as e:
                print(f"[Network] Send error: {e}")
                with self.lock:
                    try:
                        conn.close()
                    except Exception:
                        pass
                    if self.client_conn is conn:
                        self.client_conn = None

    # ------------------------------------------------------------------
    #  Watchdog helper
    # ------------------------------------------------------------------

    def control_timed_out(self) -> bool:
        """True if no valid control packet received within CONTROL_TIMEOUT."""
        with self.lock:
            return (time.time() - self.last_command_ts) > CONTROL_TIMEOUT

    def get_command(self) -> dict:
        with self.lock:
            return dict(self.latest_command)

    # ------------------------------------------------------------------
    #  Shutdown
    # ------------------------------------------------------------------

    def shutdown(self):
        for sock in (self.client_conn, self.server_socket):
            if sock:
                try:
                    sock.shutdown(socket.SHUT_RDWR)
                except Exception:
                    pass
                try:
                    sock.close()
                except Exception:
                    pass


# =============================================================================
#  Video server
# =============================================================================

class VideoServer:
    """Streams JPEG frames to a single UI client over TCP."""

    def __init__(self, camera_state: dict):
        self.camera_state  = camera_state
        self.server_socket = None
        self.lock          = threading.Lock()
        self.client_conn   = None

    def start(self):
        threading.Thread(target=self._server_loop, daemon=True).start()

    def _server_loop(self):
        self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

        # FIX: Retry with backoff instead of a tight loop
        delay = 1
        while RUNNING:
            try:
                self.server_socket.bind((HOST, VIDEO_PORT))
                break
            except OSError:
                print(f"[Video] Port in use, retrying in {delay}s...")
                time.sleep(delay)
                delay = min(delay * 2, 10)

        self.server_socket.listen(1)
        self.server_socket.settimeout(1.0)
        print(f"[Video] Listening on {HOST}:{VIDEO_PORT}")

        while RUNNING:
            try:
                conn, addr = self.server_socket.accept()
                print(f"[Video] UI connected from {addr}")
            except socket.timeout:
                continue
            except OSError:
                break

            with self.lock:
                self.client_conn = conn

            self._stream_loop(conn)

            with self.lock:
                self.client_conn = None

    def _stream_loop(self, conn):
        import cv2
        import numpy as np

        while RUNNING:
            with camera_lock:
                cam = self.camera_state.get("camera")

            if cam is None:
                time.sleep(0.1)
                continue

            try:
                frame = cam.get_frame()

                if frame is None:
                    time.sleep(0.033)
                    continue

                resized = cv2.resize(frame, (640, 480))
                ok, buf = cv2.imencode(".jpg", resized, [cv2.IMWRITE_JPEG_QUALITY, 70])
                if not ok:
                    continue

                data = buf.tobytes()
                header = struct.pack(">I", len(data))

                conn.sendall(header + data)

            except Exception as e:
                print(f"[Video] Stream error: {e}")
                with camera_lock:
                    self.camera_state["camera"] = None
                break

    def shutdown(self):
        for sock in (self.client_conn, self.server_socket):
            if sock:
                try:
                    sock.shutdown(socket.SHUT_RDWR)
                except Exception:
                    pass
                try:
                    sock.close()
                except Exception:
                    pass


# =============================================================================
#  Watchdogs
# =============================================================================

def arduino_watchdog(telemetry_manager: TelemetryManager):
    """Re-connects to Arduino if it drops off the USB bus."""
    while RUNNING:
        arduino = telemetry_manager.arduino_serial

        if arduino is None or not arduino.connected:
            port = find_arduino_port()
            if port:
                try:
                    print(f"[Arduino] Reconnecting on {port}...")
                    new_arduino = ArduinoSerial(port=port, baudrate=115200)
                    new_arduino.start()
                    telemetry_manager.arduino_serial = new_arduino
                    print("[Arduino] Reconnected.")
                except Exception as e:
                    print(f"[Arduino] Reconnect failed: {e}")
            else:
                print("[Arduino] No device found on USB bus.")

        time.sleep(3)


def camera_watchdog(camera_state: dict, video_server: VideoServer):
    """
    Restarts the OAK-D camera if it stops running.
    FIX: Uses a flag to prevent overlapping reconnect attempts.
    """
    reconnecting = False

    while RUNNING:
        with camera_lock:
            cam = camera_state.get("camera")

        running = cam is not None and getattr(cam, "running", False)

        if not running and not reconnecting:
            reconnecting = True

            def _reconnect():
                try:
                    print("[Camera] Attempting reconnect...")
                    new_cam = OakDCamera()
                    new_cam.start()
                    with camera_lock:
                        camera_state["camera"] = new_cam
                    print("[Camera] Reconnected.")
                except Exception as e:
                    print(f"[Camera] Reconnect failed: {e}")
                finally:
                    nonlocal reconnecting
                    reconnecting = False

            threading.Thread(target=_reconnect, daemon=True).start()

        time.sleep(3)


# =============================================================================
#  Control loop
# =============================================================================

def control_loop(
    network_handler: NetworkHandler,
    telemetry_manager: TelemetryManager,
    control_system: ControlSystem,
    camera_state: dict,
):
    """
    Runs at CONTROL_HZ.
    Reads pilot commands, runs PID mixing, sends motor packet to Arduino.
    """
    interval   = 1.0 / CONTROL_HZ
    prev_reset = False

    while RUNNING:
        loop_start = time.time()

        # ----------------------------------------------------------------
        # FIX: Control watchdog — zero motors if UI silent too long.
        # This mirrors the Arduino-side watchdog so there are two layers
        # of protection: the Pi zeros commands, and the Arduino also zeros
        # itself if Pi serial goes quiet.
        # ----------------------------------------------------------------
        if network_handler.control_timed_out():
            arduino = telemetry_manager.arduino_serial
            zero_motors(arduino)
            time.sleep(interval)
            continue

        cmd     = network_handler.get_command()
        actions = cmd.get("actions", {})
        mode    = cmd.get("mode", "MANUAL")

        # ----------------------------------------------------------------
        # FIX: Deadband applied to ALL modes.
        # Original code skipped deadband in STABILIZE/ANGLE HOLD/INSPECTION,
        # letting resting joystick drift pass through as live thrust.
        # ----------------------------------------------------------------
        raw_inputs = cmd.get("inputs", {})
        inputs = {
            "forward":  deadband(raw_inputs.get("forward",  0.0)),
            "yaw":      deadband(raw_inputs.get("yaw",      0.0)),
            "vertical": deadband(raw_inputs.get("vertical", 0.0)),
            "strafe":   deadband(raw_inputs.get("strafe",   0.0)),
        }

        # ----------------------------------------------------------------
        # Sensor data
        # ----------------------------------------------------------------
        pi_data     = telemetry_manager.pi_sensor_data
        orientation = pi_data.get("orientation", {})

        raw_roll  = orientation.get("roll",  0.0)
        raw_pitch = orientation.get("pitch", 0.0)

        roll  = normalize_angle(raw_roll  - control_system.roll_offset)
        pitch = normalize_angle(raw_pitch - control_system.pitch_offset)

        # FIX: depth_m lives at the top level of pi_sensor_data after the
        # pressure sensor updates it — original was reading the wrong key.
        current_depth = pi_data.get("depth_m", 0.0)

        # ----------------------------------------------------------------
        # IMU reset
        # ----------------------------------------------------------------
        imu_reset = bool(actions.get("imu_reset", False))

        if imu_reset and not prev_reset:
            print("[Control] IMU reset triggered")

            control_system.roll_offset  = raw_roll
            control_system.pitch_offset = raw_pitch

            control_system.target_roll  = 0.0
            control_system.target_pitch = 0.0
            control_system.target_depth = current_depth

            # FIX: Reset PID state so accumulated integral doesn't
            # cause a jerk immediately after the reset button is pressed.
            control_system.roll_pid.reset()
            control_system.pitch_pid.reset()
            control_system.depth_pid.reset()

            control_system.prev_small = [0.0, 0.0, 0.0, 0.0]
            control_system.prev_large = [0.0, 0.0, 0.0, 0.0]

        prev_reset = imu_reset

        # ----------------------------------------------------------------
        # Mode flags
        # ----------------------------------------------------------------
        control_system.sensitivity      = MODE_SENSITIVITY.get(mode, 1.0)
        control_system.stabilize_enabled  = mode in ("STABILIZE", "ANGLE HOLD")
        control_system.angle_hold_enabled = mode == "ANGLE HOLD"

        if "target_angle" in actions and not imu_reset:
            control_system.target_pitch = float(actions["target_angle"])

        # ----------------------------------------------------------------
        # Motor mixing
        # ----------------------------------------------------------------
        motors = control_system.update(
            imu_data={"roll": roll, "pitch": pitch},
            depth=current_depth,
            pilot_input=inputs,
        )

        # FIX: INSPECTION mode zeros ALL large motors.
        # Original only zeroed index 0 and 1, leaving rear thrusters live.
        if mode == "INSPECTION":
            motors["large"] = [0.0, 0.0, 0.0, 0.0]

        # Final safety clamp
        motors["large"] = [max(-1.0, min(1.0, x)) for x in motors["large"]]
        motors["small"] = [max(-1.0, min(1.0, x)) for x in motors["small"]]

        # Buffer command — the flush thread handles the actual serial write
        arduino = telemetry_manager.arduino_serial
        if arduino and arduino.connected:
            pi_to_arduino_time = time.time()
            cmd_id = cmd.get("id", None)
            
            if cmd_id is not None:
                network_handler.mark_arduino_send(cmd_id, pi_to_arduino_time)
            
            arduino.send_command({
                "motors":  motors,
                "actions": actions,
                "debug": {
                    "id": cmd.get("id"),
                    "ui_timestamp": cmd.get("timestamp"),
                    "pi_send_time": pi_to_arduino_time
                }
            })

        # Publish motor state back into telemetry so UI sees live values
        with camera_lock:
            cam = camera_state.get("camera")

        telemetry_manager.update_pi_sensors({
            "motors": motors,
            "control": {"mode": mode},
            "orientation": {"roll": roll, "pitch": pitch},
            "status": {
                "camera_active": (
                    cam is not None and getattr(cam, "running", False)
                )
            },
        })

        # Pace the loop
        elapsed = time.time() - loop_start
        sleep_t = interval - elapsed
        if sleep_t > 0:
            time.sleep(sleep_t)


# =============================================================================
#  Arduino flush loop
# =============================================================================

def arduino_flush_loop(telemetry_manager: TelemetryManager):
    """
    FIX: Dedicated thread that flushes Arduino command queue at a fixed rate.
    Original called flush_command() inside the control loop, coupling serial
    timing to control timing and causing write stalls to delay PID updates.
    """
    interval = 1.0 / ARDUINO_FLUSH_HZ

    while RUNNING:
        arduino = telemetry_manager.arduino_serial
        if arduino and arduino.connected:
            arduino.flush_command()
        time.sleep(interval)


# =============================================================================
#  Telemetry send loop
# =============================================================================

def telemetry_send_loop(
    network_handler: NetworkHandler,
    telemetry_manager: TelemetryManager,
):
    """Packages and enqueues telemetry for the UI at TELEMETRY_HZ."""
    interval = 1.0 / TELEMETRY_HZ

    while RUNNING:
        loop_start = time.time()

        pkt      = telemetry_manager.build_telemetry_packet()
        pkt_json = telemetry_manager.to_json(pkt)
        network_handler.send_telemetry(pkt_json)

        elapsed = time.time() - loop_start
        sleep_t = interval - elapsed
        if sleep_t > 0:
            time.sleep(sleep_t)


# =============================================================================
#  Entry point
# =============================================================================

def main():
    global RUNNING

    # ------------------------------------------------------------------
    # Arduino
    # ------------------------------------------------------------------
    arduino_serial = None

    if RUNNING_ON_PI:
        port = find_arduino_port()
        if port:
            print(f"[Arduino] Found on {port}")
            try:
                arduino_serial = ArduinoSerial(port=port, baudrate=115200)
                arduino_serial.start()
            except Exception as e:
                print(f"[Arduino] Failed to start: {e}")
                arduino_serial = None
        else:
            print("[Arduino] No device found at startup — watchdog will retry.")
    else:
        print("[Dev] Simulation mode (not Linux) — Arduino disabled.")

    # ------------------------------------------------------------------
    # Camera
    # ------------------------------------------------------------------
    camera_state = {"camera": None}

    video_server = VideoServer(camera_state)
    video_server.start()

    if RUNNING_ON_PI:
        threading.Thread(
            target=camera_watchdog,
            args=(camera_state, video_server),
            daemon=True,
        ).start()

    # ------------------------------------------------------------------
    # Telemetry / sensors
    # ------------------------------------------------------------------
    telemetry_manager = TelemetryManager(arduino_serial, camera=None)
    if RUNNING_ON_PI:
        telemetry_manager.start_sensor_thread()

    # ------------------------------------------------------------------
    # Control system
    # ------------------------------------------------------------------
    control_system = ControlSystem()

    # ------------------------------------------------------------------
    # Network
    # ------------------------------------------------------------------
    network_handler = NetworkHandler()
    network_handler.start()
    arduino_serial.network_handler = network_handler

    # ------------------------------------------------------------------
    # Background threads
    # ------------------------------------------------------------------
    threading.Thread(
        target=arduino_watchdog,
        args=(telemetry_manager,),
        daemon=True,
    ).start()

    threading.Thread(
        target=arduino_flush_loop,       # FIX: decoupled flush thread
        args=(telemetry_manager,),
        daemon=True,
    ).start()

    threading.Thread(
        target=control_loop,
        args=(network_handler, telemetry_manager, control_system, camera_state),
        daemon=True,
    ).start()

    threading.Thread(
        target=telemetry_send_loop,
        args=(network_handler, telemetry_manager),
        daemon=True,
    ).start()

    # ------------------------------------------------------------------
    # Graceful shutdown on SIGTERM (e.g. systemd stop)
    # ------------------------------------------------------------------
    def _handle_sigterm(signum, frame):
        global RUNNING
        print("[Main] SIGTERM received, shutting down.")
        RUNNING = False

    signal.signal(signal.SIGTERM, _handle_sigterm)

    # ------------------------------------------------------------------
    # Main thread — just keeps the process alive
    # ------------------------------------------------------------------
    print("[Main] System running. Ctrl+C to exit.")
    try:
        while RUNNING:
            time.sleep(0.1)

    except KeyboardInterrupt:
        print("[Main] Ctrl+C received, shutting down.")
        RUNNING = False

    # ------------------------------------------------------------------
    # FIX: Zero motors before closing serial so the Arduino watchdog
    # detects silence and also zeroes on its end.
    # ------------------------------------------------------------------
    print("[Main] Zeroing motors...")
    zero_motors(telemetry_manager.arduino_serial)
    time.sleep(0.2)

    # Stop subsystems
    telemetry_manager.stop_sensor_thread()

    if arduino_serial:
        arduino_serial.disconnect()

    network_handler.save_latency_log()
    network_handler.shutdown()
    video_server.shutdown()

    if camera_state.get("camera"):
        try:
            camera_state["camera"].stop()
        except Exception:
            pass

    print("[Main] Shutdown complete.")


if __name__ == "__main__":
    main()
