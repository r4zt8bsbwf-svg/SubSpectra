import threading
import json
import serial
import time

class ArduinoSerial:
    """Handles JSON packets to/from Arduino over USB serial."""
    def __init__(self, port="/dev/ttyACM0", baudrate=115200, timeout=1.0):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.network_handler = None

        # State shared with other threads
        self.lock = threading.Lock()
        self.latest_sensor = {}   # sensors from Arduino
        self.command_queue = {}   # latest motor commands to send

        # Serial connection placeholder
        self.ser = None
        self.alive = False
        self.connected = False

    def connect(self):
        """Open serial port."""
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=self.timeout)
            time.sleep(2)
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            self.alive = True
            self.connected = True
            print(f"[Arduino] Connected to {self.port}")
        except serial.SerialException as e:
            print(f"[Arduino] Serial connection failed: {e}")
            self.alive = False
            self.connected = False

    def disconnect(self):
        self.alive = False
        self.connected = False

        if self.ser:
            try:
                self.ser.close()
            except:
                pass
            self.ser = None

        print("[Arduino] Disconnected")

    def start(self):
        """Start background thread for reading."""
        self.connect()
        if self.alive:
            t = threading.Thread(target=self._read_loop, daemon=True)
            t.start()

    def _read_loop(self):
        buffer = ""

        while self.alive:
            try:
                raw = self.ser.read(1024)

                if not raw:
                    continue

                buffer += raw.decode('utf-8', errors='ignore')

                while "\n" in buffer:
                    line, buffer = buffer.split("\n", 1)
                    line = line.strip()

                    if not line:
                        continue

                    try:
                        packet = json.loads(line)
                        if "id" in packet and "arduino_receive_time" in packet:
                                cmd_id = packet["id"]
                                arduino_raw = packet.get("arduino_receive_time")
                                if arduino_raw is None:
                                    continue
                                arduino_time = arduino_raw / 1000.0
                                return_time = time.time()
                                if hasattr(self, "network_handler") and self.network_handler:
                                    for entry in reversed(self.network_handler.latency_log):
                                        if entry["id"] == cmd_id:
                                            entry["arduino_return_time"] = return_time
                                            break

                        with self.lock:
                            self.latest_sensor = packet

                    except json.JSONDecodeError:
                        print(f"[Arduino] Bad JSON: {line}")

            except Exception as e:
                print(f"[Arduino] Read error: {e}")
                self.disconnect()
                break

        time.sleep(0.001)

    # Public API ----------------------------------------------------------

    def get_latest_sensor(self):
        """Return most recent sensor packet."""
        with self.lock:
            return dict(self.latest_sensor)

    def send_command(self, command_dict):
        """
        Buffer a command to Arduino.
        command_dict is JSON-serializable; e.g.
        {"motors": [0.0, -0.2, ... up to 8], "timestamp": 12345.67}
        """
        with self.lock:
            self.command_queue = dict(command_dict)

    def flush_command(self):
        with self.lock:
            if not self.command_queue or not self.connected or not self.ser:
                return
            try:
                data = json.dumps(self.command_queue)

                self.ser.write((data + "\n").encode('utf-8'))
                self.ser.flush()
            except Exception as e:
                print(f"[Arduino] Write error: {e}")
                self.disconnect()
