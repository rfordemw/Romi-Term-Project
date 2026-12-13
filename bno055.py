
from micropython import const
from struct import calcsize, unpack_from
from math import pi
from time import sleep_ms


class BNO055:
    DEV_ADDR = const(0x28)
    CONFIG = const(0x00)
    IMUPLUS = const(0x08)

    class reg:
        #4.3.1
        CHIP_ID = (const(0x00), b"<B")
        #4.3.8
        PAGE_ID = (const(0x07), b"<B")

        #yaw rate address 4.3.25
        GYR_Z = (const(0x18), b"<h")

        #heading address 4.3.27
        EUL_HEADING = (const(0x1A), b"<h")

        #euler data address 4.3.27
        EUL_DATA_ALL = (const(0x1A), b"<hhh")

        #calibration status
        #4.3.54
        CALIB_STAT = (const(0x35), b"<B")

        #4.3.60
        UNIT_SEL = (const(0x3B), b"<B")

        #4.3.61
        OPR_MODE = (const(0x3D), b"<B")

        #4.3.62
        PWR_MODE = (const(0x3E), b"<B")

        #4.3.65
        AXIS_MAP_CONFIG = (const(0x41), b"<B")

        #4.3.66
        AXIS_MAP_SIGN = (const(0x42), b"<B")

    def __init__(self, i2c, heading_sign=1, yaw_sign=1):
        self._i2c = i2c
        self._buf = bytearray((0 for n in range(22)))
        self.heading_sign = heading_sign
        self.yaw_sign = yaw_sign

    def _read_reg(self, reg):
        # Determine number of bytes to read.
        length = calcsize(reg[1])

        # Create a memoryview object of the right size.
        buf = memoryview(self._buf)[:length]

        # Read from the I2C bus into the memoryview.
        self._i2c.mem_read(buf, self.DEV_ADDR, reg[0])

        # Unpack the bytes into a tuple.
        return unpack_from(reg[1], buf)

    def _write_reg(self, reg, value):
        self._buf[0] = value
        self._i2c.mem_write(memoryview(self._buf)[:1], self.DEV_ADDR, reg[0])

    def mode(self, value):
        self._write_reg(self.reg.OPR_MODE, value)
        # Datasheet waits: 19 ms entering CONFIG and 7 ms leaving it.
        sleep_ms(25 if value == self.CONFIG else 10)

    def setup(self, axis_map=0x24, axis_sign=0x00):
        
        sleep_ms(650)  # Required BNO055 power-up wait.

        if self._read_reg(self.reg.CHIP_ID)[0] != 0xA0:
            raise OSError("BNO055 was not found at address 0x28")

        self.mode(self.CONFIG)
        self._write_reg(self.reg.PAGE_ID, 0)
        self._write_reg(self.reg.PWR_MODE, 0)
        self._write_reg(self.reg.UNIT_SEL, 0)
        self._write_reg(self.reg.AXIS_MAP_CONFIG, axis_map)
        self._write_reg(self.reg.AXIS_MAP_SIGN, axis_sign)
        self.mode(self.IMUPLUS)

    def euler(self):
        """Return BNO055 heading, roll, and pitch in degrees."""
        head, roll, pitch = self._read_reg(self.reg.EUL_DATA_ALL)
        return (head / 16, roll / 16, pitch / 16)

    def heading(self):
        #return chassis heading in radians
        head = self._read_reg(self.reg.EUL_HEADING)[0]
        heading_return = self.heading_sign * (head / 16) * pi / 180
        return heading_return

    #chassis yaw rate
    def yaw_rate(self):
        #get chassis yaw rate in rad/s
        gyro_z = self._read_reg(self.reg.GYR_Z)[0]
        yaw_return = self.yaw_sign * (gyro_z / 16) * pi / 180
        return yaw_return

    # calibration status
    def calibration_status(self):
        #get calibration status and make sure they're 3
        status = self._read_reg(self.reg.CALIB_STAT)[0]
        check_status = ((status >> 4) & 0x03, (status >> 2) & 0x03)
        return check_status

    # if calibration status is good
    def is_calibrated(self):
        gyro, accel = self.calibration_status()
        return gyro == 3 and accel == 3

    #calibration profile reading
    def read_profile(self):
        """Read the 22-byte BNO055 profile in configuration mode."""
        self.mode(self.CONFIG)
        self._i2c.mem_read(self._buf, self.DEV_ADDR, 0x55)
        profile = list(self._buf)
        self.mode(self.IMUPLUS)
        return profile

    #calibration profile writing
    def write_profile(self, profile):
        """Restore a valid profile in configuration mode."""
        if len(profile) != 22 or any(not isinstance(x, int) or not 0 <= x <= 255
                                     for x in profile):
            raise ValueError("Profile must be a list of 22 bytes")

        self.mode(self.CONFIG)
        for index, value in enumerate(profile):
            self._buf[index] = value
        self._i2c.mem_write(self._buf, self.DEV_ADDR, 0x55)
        self.mode(self.IMUPLUS)
