import json
import threading
import time
import subprocess
import platform

if platform.system() == "Linux":
    from subspectra.sensors.imu_bno055 import BNO055IMU
else:
    BNO055IMU = None

class TelemetryManager:
    """
    Collects data from ArduinoSerial and other sensor sources.
    Packages JSON telemetry for the topside UI.
    """
    def __init__(self, arduino_serial):
        self.arduino_serial = arduino_serial

        # Additional Pi-based sensor data can be added here
        self.pi_sensor_data = {}
        self.lock = threading.Lock()
        
        if BNO055IMU:
            self.imu = BNO055IMU()
        else:
            self.imu = None
        self.sim_t = 0

    # ---- Pi sensor update API ---- #
    def update_pi_sensors(self, data_dict):
        """Replace or update Pi-side sensor data."""
        with self.lock:
            self.pi_sensor_data.update(data_dict)

    def get_cpu_temp(self):
        if platform.system() != "Linux":
            return None

        try:
            with open("/sys/class/thermal/thermal_zone0/temp", "r") as f:
                temp = float(f.read()) / 1000.0
                return round(temp, 1)
        except:
            return None

    # ---- Telemetry packaging ---- #
    def build_telemetry_packet(self):
        """Merge Arduino and Pi data into a single JSON serializable dict."""
        pkt = {}
        # Timestamp is useful for logging, UI, and replay
        pkt["timestamp"] = time.time()

        # Add Arduino data
        if self.arduino_serial:
            arduino_data = self.arduino_serial.get_latest_sensor()
        else:
            arduino_data = {
                "ultrasonic_cm": 50,
                "ph_raw": 512,
                "large": [0,0,0,0],
                "small": [0,0,0,0]
            }

        pkt["arduino"] = arduino_data

        # Add Pi sensor data
        with self.lock:
            pkt["pi"] = dict(self.pi_sensor_data)

        # Pi CPU
        pkt["pi"]["cpu_temp"] = self.get_cpu_temp()
        
        # IMU orientation
        if self.imu:
            orientation = self.imu.get_orientation()
            #pkt["pi"]["orientation"] = orientation if orientation else {}
        else:
            orientation = None
            # sim values below
            #import math
            
            #self.sim_t += 0.1
            
            #pkt["pi"]["orientation"] = {
                #"roll": 10 * math.sin(self.sim_t),
                #"pitch": 10 * math.cos(self.sim_t),
                #"yaw": 5 * math.sin(self.sim_t /2)
            #}
        
        pkt["pi"]["orientation"] = orientation or self.pi_sensor_data.get("orientation", {})
        return pkt

    # ---- Output helpers ---- #
    def to_json(self, pkt):
        """Return a compact JSON string."""
        try:
            return json.dumps(pkt, separators=(",", ":"))
        except Exception as e:
            print(f"[Telemetry] JSON encode error: {e}")
            return "{}"

    # Example: log to file (optional)
    def log_to_file(self, pkt, file_handle):
        """Write JSON line to an open file handle."""
        try:
            line = self.to_json(pkt)
            file_handle.write(line + "\n")
            file_handle.flush()
        except Exception as e:
            print(f"[Telemetry] Log write error: {e}")
