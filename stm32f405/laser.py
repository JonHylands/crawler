#
#   LaserRangeSensor: one ToF sensor on a shared I2C bus, behind its own shutdown (XSHUT) pin
#
#   Every sensor powers up at the default address 0x29, so they're brought up one at a time
#   (setup_all) and each is moved to its own address, as Roz's head board does
#   (Roz/head/main.py initializeRangeSensors).
#
#   update() never waits: the VL53L1X ranges continuously and is read only when it has data;
#   the VL6180X is started on one call and read on a later one.
#

from crystal_pin import output_pin
from vl53l1x import VL53L1X
from vl6180x import VL6180X
import time


class LaserRangeSensor:

    DEFAULT_ID = 0x29

    LASER_SENSOR_VL53L1X = 1
    LASER_SENSOR_VL6180X = 2

    def __init__(self, name, i2c, my_id, shutdown_pin_name, sensor_type):
        self.shutdown_pin = output_pin(shutdown_pin_name)
        self.shutdown()
        self.name = name
        self.my_id = my_id
        self.i2c = i2c
        self.sensor_type = sensor_type
        self.sensor = None
        self.distance = None        # mm; None until the first reading
        self.read_ms = None
        self.errors = 0
        self.ranging = False        # VL6180X: a single-shot measurement is under way

    def shutdown(self):
        self.shutdown_pin.value(0)

    def startup(self):
        self.shutdown_pin.value(1)

    @property
    def working(self):
        return self.sensor is not None

    def setup_sensor(self):
        """Power this sensor up (the others still shut down, or already moved) and move it to
        its own address. A sensor that fails is left out (working is False)."""
        self.startup()
        time.sleep_ms(50)
        try:
            if self.sensor_type == self.LASER_SENSOR_VL53L1X:
                sensor = VL53L1X(address=self.DEFAULT_ID, i2c_driver=self.i2c)
                sensor.sensor_init()
                time.sleep_ms(10)
                if self.my_id != self.DEFAULT_ID:
                    sensor.set_i2c_address(self.my_id)
                    time.sleep_ms(10)
                sensor.set_distance_mode(1)            # short: up to 1.3 m, better in sunlight
                sensor.set_timing_budget_in_ms(20)
                sensor.set_inter_measurement_in_ms(25)  # must be at least the timing budget
                sensor.start_ranging()
            else:
                sensor = VL6180X(self.i2c, self.DEFAULT_ID)
                if self.my_id != self.DEFAULT_ID:
                    sensor.address(self.my_id)
                    time.sleep_ms(10)
            self.sensor = sensor
        except Exception as ex:
            print('Range sensor {}: setup failed: {}'.format(self.name, ex))
            self.sensor = None

    def update(self):
        if self.sensor is None:
            return
        try:
            if self.sensor_type == self.LASER_SENSOR_VL53L1X:
                if self.sensor.check_for_data_ready():
                    self.distance = self.sensor.get_distance()
                    self.sensor.clear_interrupt()
                    self.read_ms = time.ticks_ms()
            else:
                if not self.ranging:
                    self.sensor.start_range()
                    self.ranging = True
                elif self.sensor.range_ready():
                    self.distance = self.sensor.read_range()
                    self.ranging = False
                    self.read_ms = time.ticks_ms()
        except Exception as ex:
            self.errors += 1
            self.ranging = False
            if self.errors > 50:
                print('Range sensor {}: too many errors ({}), giving up'.format(self.name, ex))
                self.sensor = None

    def age_ms(self):
        if self.read_ms is None:
            return None
        return time.ticks_diff(time.ticks_ms(), self.read_ms)

    def __repr__(self):
        return 'LaserRangeSensor({}: {})'.format(self.name, self.distance)


def setup_all(sensors):
    """Bring the sensors up one at a time: all shut down, then each started and readdressed."""
    for sensor in sensors:
        sensor.shutdown()
    time.sleep_ms(100)
    for sensor in sensors:
        sensor.setup_sensor()
