**Romi Term Project — Mecha17**
**Project website:** https://rfordemw.github.io/Romi-Term-Project/

Files for the Romi robot term project for ME 4305 at Cal Poly SLO by Mecha17 Raegan Fordemwalt. The robot uses a line-sensor array, wheel encoders, an IMU, and a bump sensor to navigate a multi-stage track.

**Custom MicroPython firmware:** (Download and flash this before use)
https://github.com/charlierefvem/micropython/actions/runs/40020796366#artifacts

**File List:**

- main.py - Hardware setup, shared Cell values, task creation, and scheduler startup.
- taskuser.py - USB menu, task setup, printing.
- taskline.py - Line centroid calculation, bounded line steering, target-line detection, IMU head following, game track state machine, and safe stop behavior.
- taskmotor.py - Per-wheel closed-loop speed task and PI controller.
- motor.py - Motor-driver
- encoder.py - Encoder driver.
- bno055.py - BNO055 IMU driver.
- line_calibration.py - Validation, save, and load helpers for line-sensor calibration.
- imu_calibration.py - Validation, save, and load helpers for IMU calibration.


**Repository contents:**

`index.html` — portfolio page.
`style.css` — page styling.
`assets/` — the robot photo, course roadmap, and task and state-machine diagrams.
Project firmware files and supporting modules — see their locations in this repository.

**Firmware setup:**
- Microcontroller: ST NUCLEO-L476RG
- IMU: BNO055, connected to I2C2
- Bump sensors: Pololu item 3674
- Line sensor: QTR-HD-13RC, Pololu item 4113
- Drive: Romi chassis, motor driver, two motors, and wheel encoder

**Pinout map**

The following pin assignments are defined in main.py. Verify these assignments before moving the checkpoint to another Romi.

- Right Motor PWM: PA8, Timer 1 Channel 1
- Right Motor Direction: PC8
- Right Motor Enable: PC9
- Left Motor PWM: PA9, Timer 1 Channel 2
- Right Wheel Encoder: PB4, PB5, Timer 3, Sign -1
- Left Wheel Encoder: PB6, PB7, Timer 4, Sign +1
- Line Sensor 1: PA0
- Line Sensor 2: PA1
- Line Sensor 3: PA4
- Line Sensor 4: PB0
- Line Sensor 5: PC1
- Line Sensor 6: PC0
- Line Sensor 7: PC2
- Line Sensor 8: PC3
- Line Sensor 9: PA6
- Line Sensor 10: PA7
- Line Sensor 11: PC4
- Line Sensor 12: PB1
- Line Sensor 13: PC5
- Odd Line-Sensor Enable: PB14
- Even Line-Sensor Enable: PB13
- BNO055 IMU I2C Bus: I2C2
- BNO055 SCL: PB10
BNO055 SDA: PB11
BNO055 I2C Address: 0x28
BNO055 Axis Map: 0x24
BNO055 Axis Sign: 0x00
Nucleo blue button: PC13
Bump sensor input: PC6

