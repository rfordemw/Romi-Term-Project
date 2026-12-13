from math import pi


class TaskMotor:
    def __init__(self, enc, mot, controller, go, omega_sp,
                 kp, ki, V_bat, omega_measured):
        self.enc = enc
        self.mot = mot
        self.controller = controller
        self.go = go
        self.omega_sp = omega_sp
        self.kp = kp
        self.ki = ki
        self.V_bat = V_bat
        self.omega_measured = omega_measured
        self.state = 0
        self.test_kp = 0
        self.test_ki = 0

    def run(self):
        while True:
            if self.state == 0:
                if self.go.value:
                    self.test_kp = self.kp.value
                    self.test_ki = self.ki.value
                    self.controller.reset()
                    self.mot.set_effort(0)
                    self.enc.zero()
                    self.mot.enable()
                    self.state = 1

            elif self.state == 1:
                if not self.go.value:
                    self.mot.disable()
                    self.state = 0
                else:
                    self.enc.update()
                    velocity = self.enc.get_velocity() * (2 * pi / 1440) * 1000000
                    self.omega_measured.value = velocity
                    voltage = self.controller.run(
                        self.omega_sp.value, velocity, self.test_kp, self.test_ki)
                    duty = min(100, max(-100, 100 * voltage / self.V_bat))
                    self.mot.set_effort(duty)

            yield self.state


class ClosedLoop:
    def __init__(self, V_min, V_max):
        self.V_min = V_min
        self.V_max = V_max
        self.integral = 0

    def reset(self):
        self.integral = 0

    def run(self, omega_sp, omega_k, kp, ki):
        error = omega_sp - omega_k
        V_req = kp * error + ki * self.integral
        V_sat = min(self.V_max, max(self.V_min, V_req))
        residual = V_req - V_sat
        if not ((residual > 0 and ki * error > 0) or
                (residual < 0 and ki * error < 0)):
            self.integral += error
        return V_sat
