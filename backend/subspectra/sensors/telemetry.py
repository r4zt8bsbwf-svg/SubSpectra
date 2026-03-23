import json
import threading
import time
import subprocess
import platform

if platform.system() == "Linux":
    from subspectra.sensors.imu_bno055 import BNO055IMU
    from subspectra.sensors.pressure import PressureSensor
    from subspectra.sensors.temperature import TemperatureSensor
else:
    BNO055IMU = None
    PressureSensor = None
    TemperatureSensor = None
    

class TelemetryManager:
    """
    Collects data from ArduinoSerial and other sensor sources.
    Packages JSON telemetry for the topside UI.
    """
    def __init__(self, arduino_serial, camera=None):
        self.camera = camera
        self.arduino_serial = arduino_serial

        # Additional Pi-based sensor data can be added here
        self.pi_sensor_data = {}
        self.lock = threading.Lock()
        
        if BNO055IMU:
            self.imu = BNO055IMU()
        else:
            self.imu = None
        self.sim_t = 0
        
        # Pressure sensor
        if PressureSensor:
            try:
                self.pressure_sensor = PressureSensor()
            except Exception as e:
                print(f"[Telemetry] Pressure sensor init failed: {e}")
                self.pressure_sensor = None
        else:
            self.pressure_sensor = None
            
        # Temperature sensor
        if TemperatureSensor:
            try:
                self.temperature_sensor = TemperatureSensor()
            except Exception as e:
                print(f"[Telemetry] Temperature sensor init failed: {e}")
                self.temperature_sensor = None
        else:
            self.temperature_sensor = None
            
        self.sensor_thread = None
        self.sensor_thread_running = False
        
        # watchdog tracking
        self.last_sensor_update = time.time()
        self.sensor_timeout = 2.0 # seconds before sensor considered stalled
        
        # Depth auto-calibration
        self.surface_pressure_kpa = None
        self.depth_calibrated = False
        
        # error counters
        self.sensor_errors = {
            "pressure" : 0,
            "temperature": 0,
            "imu": 0
}
        
    def start_sensor_thread(self):
        """Start background sensor polling thread."""
        if self.sensor_thread is None:
            self.sensor_thread_running = True
            self.sensor_thread = threading.Thread(target=self._sensor_loop, daemon=True)
            self.sensor_thread.start()
            
    def stop_sensor_thread(self):
        """Stop background sensor polling."""
        self.sensor_thread_running = False
        
    def _sensor_loop(self):
        """Continuously read Pi sensors and store latest values."""
        while self.sensor_thread_running:

            data = {}

            # Pressure sensor
            if self.pressure_sensor:
                try:
                    pressure_data = self.pressure_sensor.read()

                    if pressure_data:
                        pressure_kpa = pressure_data.get("pressure_kpa")

                        if pressure_kpa is not None:
                            # auto depth calibration
                            if not self.depth_calibrated:
                                self.surface_pressure_kpa = pressure_kpa
                                self.depth_calibrated = True
                                print(f"[Telemetry] Depth calibrated at {pressure_kpa:.2f} kPa")

                            # -------- DEPTH CALCULATION --------
                            depth_m = max(
                                 0.0,
                                 (pressure_kpa - self.surface_pressure_kpa) / 9.80665
                            )

                            pressure_data["depth_m"] = round(depth_m, 2)

                        data.update(pressure_data)
                        self.sensor_errors["pressure"] = 0

                    else:
                        self.sensor_errors["pressure"] += 1

                except Exception as e:
                    print(f"[Telemetry] Pressure read error: {e}")
                    self.sensor_errors["pressure"] += 1
                    

            # Temperature sensor
            if self.temperature_sensor:
                try:
                    temp_data = self.temperature_sensor.read()
                    if temp_data:
                        data.update(temp_data)
                        self.sensor_errors["temperature"] = 0
                    else:
                        self.sensor_errors["temperature"] += 1
                except Exception as e:
                    print(f"[Telemetry] Temperature read error: {e}")
                    self.sensor_errors["temperature"] += 1
                    

            # IMU orientation
            if self.imu:
                try:
                    orientation = self.imu.get_orientation()
                    if orientation:
                        data["orientation"] = orientation
                        self.sensor_errors["imu"] = 0
                    else:
                        self.sensor_errors["imu"] += 1
                except Exception as e:
                    print(f"[Telemetry] IMU read error: {e}")
                    self.sensor_errors["imu"] += 1
                    

            # Update shared sensor data
            if data:
                self.update_pi_sensors(data)
                self.last_sensor_update = time.time()
                
            # Global sensor timeout watchdog
            if time.time() - self.last_sensor_update > self.sensor_timeout:
                if platform.system == "Linux":
                    print("[Telemetry] WARNING: Sensor thread stalled")
                self.last_sensor_update = time.time()
                
            # Watchdog reset logic
            if self.sensor_errors["pressure"] > 5:
                self._reset_pressure()

            if self.sensor_errors["temperature"] > 5:
                self._reset_temperature()

            if self.sensor_errors["imu"] > 5:
                self._reset_imu()

            # Sensor update rate (10 Hz)
            time.sleep(0.1)
            
    def _reset_pressure(self):
        try:
            print("[Telemetry] Resetting pressure sensor")
            self.pressure_sensor = PressureSensor()
            self.sensor_errors["pressure"] = 0
        except Exception as e:
            print(f"[Telemetry] Pressure reset failed: {e}")


    def _reset_temperature(self):
        try:
            print("[Telemetry] Resetting temperature sensor")
            self.temperature_sensor = TemperatureSensor()
            self.sensor_errors["temperature"] = 0
        except Exception as e:
            print(f"[Telemetry] Temperature reset failed: {e}")


    def _reset_imu(self):
        try:
            print("[Telemetry] Resetting IMU")
            self.imu = BNO055IMU()
            self.sensor_errors["imu"] = 0
        except Exception as e:
            print(f"[Telemetry] IMU reset failed: {e}")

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
        
        pkt["status"] = {
            "arduino_connected": self.arduino_serial is not None,
            "camera_active": self.camera is not None  # you can refine later
        }

        # Add Arduino data
        if self.arduino_serial:
            arduino_data = self.arduino_serial.get_latest_sensor()
        else:
            arduino_data = {
                "ultrasonic_cm": 50,
                "ph": 7.0,
                "tds": 350,
                "temp_c": 20,
                "large": [0,0,0,0],
                "small": [0,0,0,0]
            }

        # ---- SAFETY CHECK ----
        if not isinstance(arduino_data, dict):
            arduino_data = {}

        # ---- NORMALIZATION ----
        if "water" in arduino_data:
            pkt["arduino"] = {
                "temp_c": arduino_data.get("water", {}).get("temp_c"),
                "ph": arduino_data.get("water", {}).get("ph"),
                "tds": arduino_data.get("water", {}).get("tds"),
                "ultrasonic_cm": arduino_data.get("distance", {}).get("ultrasonic_cm"),
                "large": arduino_data.get("motors", {}).get("large", [0,0,0,0]),
                "small": arduino_data.get("motors", {}).get("small", [0,0,0,0]),
            }
        else:
            pkt["arduino"] = {
                "temp_c": arduino_data.get("temp_c"),
                "ph": arduino_data.get("ph"),
                "tds": arduino_data.get("tds"),
                "ultrasonic_cm": arduino_data.get("ultrasonic_cm"),
                "large": arduino_data.get("large", [0,0,0,0]),
                "small": arduino_data.get("small", [0,0,0,0]),
            }

        # Add Pi sensor data
        with self.lock:
            pkt["pi"] = dict(self.pi_sensor_data) if self.pi_sensor_data else {}

        # Pi CPU
        pkt.setdefault("pi", {})
        pkt["pi"]["cpu_temp"] = self.get_cpu_temp()
        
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
