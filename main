from pyb              import Pin, Timer, USB_VCP, ADC, I2C, ExtInt
from bno055 import BNO055
from imu_calibration import save_calibration, load_calibration
from time             import sleep_ms
from motor            import MotorDriver
from encoder          import Encoder
from taskmotor        import TaskMotor, ClosedLoop
import gc
gc.collect()
from taskuser         import TaskUser
import cotask
gc.collect()
from taskline         import TaskLine

class Cell:
    def __init__(self, value = None):
        self.value = value
 
ser = USB_VCP()

 
pwm_tim = Timer(1, freq=20_000)

channels = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13]

sensor_adc = (
    ADC(Pin.cpu.A0), #Sensor 1
    ADC(Pin.cpu.A1), #Sensor 2    
    ADC(Pin.cpu.A4), #Sensor 3
    ADC(Pin.cpu.B0), #Sensor 4
    ADC(Pin.cpu.C1), #Sensor 5
    ADC(Pin.cpu.C0), #Sensor 6
    ADC(Pin.cpu.C2), #Sensor 7
    ADC(Pin.cpu.C3), #Sensor 8
    ADC(Pin.cpu.A6), #Sensor 9
    ADC(Pin.cpu.A7), #Sensor 10    
    ADC(Pin.cpu.C4), #Sensor 11
    ADC(Pin.cpu.B1), #Sensor 12
    ADC(Pin.cpu.C5), #Sensor 13
)

sensor_odd = Pin(Pin.cpu.B14, Pin.OUT_PP)
sensor_even = Pin(Pin.cpu.B13, Pin.OUT_PP)
sensor_odd.low() #start low for battery preservation
sensor_even.low()

CALIBRATION_FILE = "line_calibration.json"
IMU_FILE = "imu_calibration.json"

#Gyro setup
AXIS_MAP = 0x24 
#BNO055 connected to I2C2, PB10 = SCL and PB11 = SDA
#Sensor x forward, sensor y left, and sensor z upward.
AXIS_SIGN = 0x00

MIN_SPAN = 100

SENSOR_POSITIONS_MM = (24, 20, 16, 12, 8, 4, 0, -4, -8, -12, -16, -20, -24)


#Driver class objects
right_mot = MotorDriver(Pin.cpu.A8, Pin.cpu.C8, Pin.cpu.C9, pwm_tim, 1)
left_mot = MotorDriver(Pin.cpu.A9, Pin.cpu.B8, Pin.cpu.B9, pwm_tim, 2)
 
right_enc = Encoder(3, 1, 2, Pin.cpu.B4, Pin.cpu.B5, sign = -1)
left_enc = Encoder(4, 1, 2, Pin.cpu.B6, Pin.cpu.B7)


#Closed-loop controller setup
V_bat = 7.2

motor_period_ms = 50
user_period_ms = 0

left_controller = ClosedLoop(-V_bat, V_bat)
right_controller = ClosedLoop(-V_bat, V_bat)


#Shared variables changed by TaskUser
left_omega_sp = Cell(2.0)
right_omega_sp = Cell(2.0)
kp = Cell(0.5)
ki = Cell(0.025)
l_go = Cell(False)          
r_go = Cell(False)          
calibration = Cell(None)
lane_go = Cell(False)
lane_done = Cell(False)
button_request = Cell(False)
bump = Pin(Pin.cpu.C6, Pin.IN, Pin.PULL_UP)

def blue_button_isr(line):
    button_request.value = True


line_kp = Cell(0.15)
base_speed = Cell(4.0)
line_go = Cell(False)


# IMU steering settings. Positive yaw rate makes Romi turn left.
imu_data = Cell(None)
imu_go = Cell(False)
yaw_sp = Cell(0.7)
yaw_kp = Cell(0.5) # rad/s
WHEEL_SP_LIMIT = 15.0   # rad/s

#measured values for dt
left_omega_measured = Cell(0.0)
right_omega_measured = Cell(0.0)

#Class Objects
left_mot_task = TaskMotor(
            left_enc, left_mot, left_controller, l_go,
            left_omega_sp, kp, ki, V_bat, left_omega_measured
        )

right_mot_task = TaskMotor(
            right_enc, right_mot, right_controller, r_go,
            right_omega_sp, kp, ki, V_bat, right_omega_measured
        )

user_task = TaskUser(
            l_go, r_go, ser, left_omega_sp, right_omega_sp,
            base_speed, line_kp, line_go, kp, ki, sensor_adc,
            calibration, channels, CALIBRATION_FILE, MIN_SPAN,
            lane_go, lane_done, yaw_sp, yaw_kp, sensor_odd,
            sensor_even, button_request
        )

line_task = TaskLine(
            user_task.read_sensor_values, calibration,
            SENSOR_POSITIONS_MM, left_omega_sp, right_omega_sp,
            base_speed, line_kp, line_go, l_go, r_go,
            imu_data, imu_go, yaw_sp, yaw_kp,
            WHEEL_SP_LIMIT, lane_go, lane_done,
            left_omega_measured, right_omega_measured,
            sensor_odd, sensor_even, bump
        )



def main():

    # calibration, motors disabled

    left_mot.disable()
    right_mot.disable()
    imu_data.value = setup_imu()
    button_irq = ExtInt(Pin.cpu.C13, ExtInt.IRQ_RISING, Pin.PULL_NONE, blue_button_isr)



    

    #start not moving
    line_go.value = False
    imu_go.value = False



    cotask.task_list.append(cotask.Task(left_mot_task.run(), name = "left motor task", priority = 2, profile = False, period = motor_period_ms))
    cotask.task_list.append(cotask.Task(right_mot_task.run(), name = "right motor task", priority = 2, profile = False, period = motor_period_ms))
    cotask.task_list.append(cotask.Task(user_task.run(), name = "user task", priority = 0, profile = False, period = user_period_ms))
    cotask.task_list.append(cotask.Task(line_task.run(), name = " line task", priority = 1, profile = False, period = 30))
 
    try: 
        while True:
           
            cotask.task_list.pri_sched()
 
 
    except KeyboardInterrupt:
        pass
 
    finally:
## cleanup/shutdown code
        left_mot.disable()
        right_mot.disable()
        button_irq.disable()
 
        
        print(cotask.task_list.profile())
       
def setup_imu():
    i2c = I2C(2, I2C.MASTER, baudrate=400000)
    imu = BNO055(i2c)

    imu.setup(AXIS_MAP, AXIS_SIGN)

    try:
        calibration = load_calibration(IMU_FILE, AXIS_MAP, AXIS_SIGN)
        imu.write_profile(calibration["profile"])
        print("Saved IMU calibration loaded.")

    except (OSError, ValueError, KeyError, TypeError):
        print("Keep Romi still, then use the six IMU orientations.")

        while not imu.is_calibrated():
            gyro, accel = imu.calibration_status()
            print("gyro = {}, accel = {}".format(gyro, accel))
            sleep_ms(500)

        calibration = {
            "mode": BNO055.IMUPLUS,
            "axis_map": AXIS_MAP,
            "axis_sign": AXIS_SIGN,
            "profile": imu.read_profile(),
        }
        save_calibration(IMU_FILE, calibration, AXIS_MAP, AXIS_SIGN)
        print("IMU calibration saved.")
    return imu



if __name__ == '__main__':
    main ()
 
