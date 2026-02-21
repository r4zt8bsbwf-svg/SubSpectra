import board
import busio
import adafruit_bno055


class BNO055IMU:
    def __init__(self):
        try:
            i2c = busio.I2C(board.SCL, board.SDA)
            self.sensor = adafruit_bno055.BNO055_I2C(i2c)
            self.connected = True
        except Exception as e:
            print(f"[IMU] Initialization failed: {e}")
            self.sensor = None
            self.connected = False

    def get_orientation(self):
        if not self.connected:
            return None

        try:
            # Euler angles: heading (yaw), roll, pitch
            heading, roll, pitch = self.sensor.euler

            return {
                "roll": roll if roll is not None else 0.0,
                "pitch": pitch if pitch is not None else 0.0,
                "yaw": heading if heading is not None else 0.0
            }

        except Exception as e:
            print(f"[IMU] Read error: {e}")
            return None
