import ms5837

class PressureSensor:

    def __init__(self):

        self.sensor = ms5837.MS5837_30BA()

        if not self.sensor.init():
            raise RuntimeError("MS5837 pressure sensor failed to initialize")

        self.sensor.setFluidDensity(ms5837.DENSITY_FRESHWATER)

    def read(self):

        if not self.sensor.read():
            return None

        return {
            "pressure_kpa": self.sensor.pressure(ms5837.UNITS_kPa),
            "depth_m": self.sensor.depth()
        }
