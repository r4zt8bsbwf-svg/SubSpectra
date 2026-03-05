import ms5837

class TemperatureSensor:

    def __init__(self):

        self.sensor = ms5837.MS5837_30BA()

        if not self.sensor.init():
            raise RuntimeError("MS5837 temperature sensor failed to initialize")

    def read(self):

        if not self.sensor.read():
            return None

        return {
            "water_temp_c": self.sensor.temperature()
        }
