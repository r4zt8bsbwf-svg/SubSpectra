import threading
import time
import socket
import json
import platform

from subspectra.control.arduino import ArduinoSerial
from subspectra.sensors.telemetry import TelemetryManager

RUNNING_ON_PI = platform.system() == "Linux"

# ------------------ Configuration ------------------ #
TELEMETRY_HZ = 15.0
COMMAND_LOOP_HZ = 15.0
HOST = "0.0.0.0"    # listen on all interfaces
PORT = 5055         # same as earlier testing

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


import math
def arduino_command_loop(arduino_serial):

    if not arduino_serial:
        return

    """
    Regularly flush buffered command to Arduino at fixed rate.
    """
    interval = 1.0 / COMMAND_LOOP_HZ
    t = 0.0
    while True:
	# ---- Simulated motor commands ----
        large = [
            0.5 * math.sin(t),
            0.5 * math.cos(t),
            0.3 * math.sin(t / 2),
            0.0
        ]

        small = [
            0.4 * math.cos(t),
            0.0,
            -0.4 * math.sin(t),
            0.0
        ]

        arduino_serial.send_command({
            "large": large,
            "small": small
        })

        arduino_serial.flush_command()

        t += 0.1


def telemetry_send_loop(network_handler, telemetry_manager):
    """
    Build telemetry packet and send to Mac at fixed rate.
    """
    interval = 1.0 / TELEMETRY_HZ
    while True:
        pkt = telemetry_manager.build_telemetry_packet()
        pkt_json = telemetry_manager.to_json(pkt)
        network_handler.send_telemetry(pkt_json)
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

    # Network
    network_handler = NetworkHandler(arduino_serial, telemetry_manager)
    network_handler.start()

    # Start command flush loop
    t_cmd = threading.Thread(
        target=arduino_command_loop, args=(arduino_serial,), daemon=True
    )
    t_cmd.start()

    # Start telemetry send loop
    t_tel = threading.Thread(
        target=telemetry_send_loop, args=(network_handler, telemetry_manager), daemon=True
    )
    t_tel.start()

    print("[Main] System running. Ctrl+C to exit.")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print("[Main] Shutting down.")
        if arduino_serial:
            arduino_serial.disconnect()
        network_handler.shutdown()

if __name__ == "__main__":
    main()
