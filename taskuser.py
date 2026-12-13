from line_calibration import save_calibration, load_calibration


class TaskUser:
    def __init__(self, l_go, r_go, vcp, left_omega_sp,
                 right_omega_sp, base_speed, line_kp, line_go,
                 kp, ki, sensor_adc, calibration, channels,
                 calibration_file, min_span, lane_go, lane_done,
                 yaw_sp, yaw_kp, sensor_odd, sensor_even,
                 button_request):

        self.l_go = l_go
        self.r_go = r_go
        self.line_go = line_go
        self.lane_go = lane_go
        self.lane_done = lane_done

        self.vcp = vcp
        self.sensor_adc = sensor_adc

        self.calibration = calibration
        self.channels = channels
        self.calibration_file = calibration_file
        self.min_span = min_span

        self.sensor_odd = sensor_odd
        self.sensor_even = sensor_even
        self.button_request = button_request

        self.kp = kp
        self.ki = ki
        self.line_kp = line_kp
        self.base_speed = base_speed
        self.yaw_sp = yaw_sp
        self.yaw_kp = yaw_kp

        self.left_omega_sp = left_omega_sp
        self.right_omega_sp = right_omega_sp

        self.black_averages = None

        try:
            self.calibration.value = load_calibration(
                calibration_file, channels, min_span
            )

        except (OSError, ValueError, KeyError, TypeError):
            self.calibration.value = None
            print("Line calibration failed to load")


    def read_sensor_values(self):
        return [adc.read() for adc in self.sensor_adc]


    def capture_averages(self, samples=20):
        totals = [0] * len(self.sensor_adc)

        for _ in range(samples):
            for i, adc in enumerate(self.sensor_adc):
                totals[i] += adc.read()

        return [total / samples for total in totals]


    def run(self):
        # 0: idle
        # 1: track sequence
        # 2: standalone line following
        # 3: calibrate black
        # 4: calibrate white
        # 5: numeric input

        state = 0
        target = None
        text = ""
        skip_lf = False

        while True:
            char = None

            if self.vcp.any():
                data = self.vcp.read(1)

                if data:
                    char = chr(data[0])

                    # Treat a CRLF pair as one Enter press.
                    if char == "\n" and skip_lf:
                        char = None
                        skip_lf = False

                    elif char == "\r":
                        skip_lf = True

                    else:
                        skip_lf = False

            # Ignore button presses while another operation is active.
            if state != 0:
                self.button_request.value = False

            # X stops; E stops and exits.
            if char in ("x", "X", "e", "E"):
                self.lane_go.value = False
                self.line_go.value = False
                self.l_go.value = False
                self.r_go.value = False

                self.sensor_odd.low()
                self.sensor_even.low()

                state = 0

                if char in ("e", "E"):
                    raise KeyboardInterrupt

            elif state == 0:
                # Blue button or M starts the track.
                if self.button_request.value or char in ("m", "M"):
                    self.button_request.value = False
                    self.lane_done.value = False
                    self.lane_go.value = True
                    state = 1

                # F starts standalone line following.
                elif char in ("f", "F"):
                    self.line_go.value = True
                    state = 2

                # B begins line-sensor calibration.
                elif char in ("b", "B"):
                    self.line_go.value = False
                    self.l_go.value = False
                    self.r_go.value = False

                    self.sensor_odd.high()
                    self.sensor_even.high()

                    state = 3

                # Select a value to change.
                elif char in (
                    "p", "P", "i", "I", "j", "J",
                    "z", "Z", "v", "V", "y", "Y"
                ):
                    target = char.lower()
                    text = ""
                    state = 5

            elif state == 1:
                # Wait for the track sequence to finish or fault.
                if self.lane_done.value or not self.lane_go.value:
                    self.lane_go.value = False
                    state = 0

            elif state == 2:
                # Standalone line following ended.
                if not self.line_go.value:
                    state = 0

            elif state == 3 and char in ("\r", "\n"):
                # Sensors are over black.
                self.black_averages = self.capture_averages()
                state = 4

            elif state == 4 and char in ("\r", "\n"):
                # Sensors are over white.
                data = {
                    "channels": self.channels,
                    "black": self.black_averages,
                    "white": self.capture_averages()
                }

                try:
                    save_calibration(
                        self.calibration_file,
                        data,
                        self.channels,
                        self.min_span
                    )
                    self.calibration.value = data

                except (OSError, ValueError):
                    pass

                self.black_averages = None
                self.sensor_odd.low()
                self.sensor_even.low()
                state = 0

            elif state == 5 and char is not None:
                if char in ("\r", "\n"):
                    try:
                        value = float(text)

                        if target == "p" and 0 <= value <= 100:
                            self.kp.value = value

                        elif target == "i" and 0 <= value <= 100:
                            self.ki.value = value

                        elif target == "j" and 0 <= value <= 5:
                            self.line_kp.value = value

                        elif target == "z" and 0 <= value <= 100:
                            self.yaw_kp.value = value

                        elif target == "y" and 0 <= value <= 100:
                            self.yaw_sp.value = value

                        elif target == "v" and 0 <= value <= 50:
                            self.base_speed.value = value
                            self.left_omega_sp.value = value
                            self.right_omega_sp.value = value

                    except ValueError:
                        pass

                    state = 0

                elif char in ("\x7f", "\x08"):
                    text = text[:-1]

                elif char in "0123456789.-" and len(text) < 16:
                    text += char

            yield state