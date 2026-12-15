""" MECHA 15 - ROMI """
"""Integrated application: motor tasks, user task, line task, and BNO055."""

import cotask
from array import array
from pyb import Pin, Timer, USB_VCP, ADC, I2C, ExtInt

from motor import MotorDriver
from encoder import Encoder
from taskmotor import TaskMotor, ClosedLoop
from taskuser import TaskUser
from taskline import TaskLine
from imu_driver import BNO055
from imu_calibration import load_calibration as load_imu_calibration, calibrate_imu
from bumpsensor import Bump
from racetrack_new import RaceTrack


class Cell:
    def __init__(self, value=None):
        self.value = value
        

ser = USB_VCP()
n_samples = 101
pwm_tim = Timer(1, freq=20_000)

channels = [2, 4, 6, 8, 12, 1, 3, 5, 7, 9, 11, 13]
sensor_pins = (
    Pin.cpu.C5, Pin.cpu.A6, Pin.cpu.A7, Pin.cpu.B1,
    Pin.cpu.A0, Pin.cpu.A1, Pin.cpu.A4, Pin.cpu.B0,
    Pin.cpu.C1, Pin.cpu.C0, Pin.cpu.C2, Pin.cpu.C3,
)
sensor_adc = [ADC(pin) for pin in sensor_pins]

CALIBRATION_FILE = "line_calibration.json"
IMU_CALIBRATION_FILE = "imu_calibration.json"
MIN_SPAN = 100
SENSOR_POSITIONS_MM = (24, 20, 16, 12, 4, 0, -4, -8, -12, -16, -20, -24)

right_mot = MotorDriver(Pin.cpu.A8, Pin.cpu.C8, Pin.cpu.C9, pwm_tim, 1)
left_mot = MotorDriver(Pin.cpu.A9, Pin.cpu.B8, Pin.cpu.B9, pwm_tim, 2)
right_enc = Encoder(3, 1, 2, Pin.cpu.B4, Pin.cpu.B5, sign=-1)
left_enc = Encoder(8, 1, 2, Pin.cpu.C6, Pin.cpu.C7)

V_bat = 7.2
motor_period_ms = 50
user_period_ms = 0
line_period_ms = 30
Ts = motor_period_ms / 1000

left_controller = ClosedLoop(-V_bat, V_bat)
right_controller = ClosedLoop(-V_bat, V_bat)

left_omega_sp = Cell(0.0)
right_omega_sp = Cell(0.0)
base_speed = Cell(5.0)
kp = Cell(0.2)                           # Observer feedback + discrete PI Kp = 0.5, Ki_s = 0.04
ki_c = Cell(0.8)                         # Unstable at 2 rad/s: motor jitter and serial disconnect
ki = Cell(ki_c.value*Ts)                 # DISCRETE KI VALUE -> Ki_s = Ki_c*Ts = (.8)(.05) = .04
line_kp = Cell(0.5)

line_go = Cell(False)
l_go = Cell(False)
r_go = Cell(False)
l_done = Cell(False)
r_done = Cell(False)

# These two flags are only for the complete M-command lane-change maneuver.
man_go = Cell(False)
man_done = Cell(False)

l_data = array('f', [0] * (n_samples * 5))
r_data = array('f', [0] * (n_samples * 5))
calibration = Cell(None)

race_start = Cell(False)      # Auto-starts this temporary S1 → S2 test.
race_done = Cell(False)
race_error = Cell(False)
line_status = Cell(0)         # Placeholder; S1/S2 do not use it yet.
line_lost = Cell(False)


left_mot_task = TaskMotor(
    left_enc, left_mot, left_controller, "left", l_go, l_done, l_data,
    left_omega_sp, kp, ki, motor_period_ms, user_period_ms, V_bat, line_go
)

right_mot_task = TaskMotor(
    right_enc, right_mot, right_controller, "right", r_go, r_done, r_data,
    right_omega_sp, kp, ki, motor_period_ms, user_period_ms, V_bat, line_go
)

user_task = TaskUser(
    l_go, r_go, l_done, r_done, l_data, r_data, ser,
    left_omega_sp, right_omega_sp, base_speed, line_kp, line_go,
    kp, ki, motor_period_ms, user_period_ms, V_bat, sensor_adc,
    calibration, channels, CALIBRATION_FILE, MIN_SPAN, man_go, man_done
)

bump_sensor = Bump()


# Blue Nucleo user button (B1): PC13, active HIGH when pressed
blue_button = pyb.Pin(pyb.Pin.cpu.C13, pyb.Pin.IN)


def button_start_task():
    was_pressed = False

    while True:
        pressed = bool(blue_button.value())

        # Start once per press. Holding the button cannot restart the race.
        if pressed and not was_pressed and not race_done.value and not race_error.value:
            print("Blue button pressed: starting racetrack")
            race_start.value = True

        was_pressed = pressed
        yield


def startup_imu(i2c, imu):
    """Configure and calibrate before the scheduler is started."""
    if BNO055.DEV_ADDR not in i2c.scan():
        raise RuntimeError("BNO055 not found on I2C bus")
    if imu.chip_id() != 0xA0:
        raise RuntimeError("Unexpected BNO055 chip ID")

    imu.configure()
    try:
        imu_calibration = load_imu_calibration(
            IMU_CALIBRATION_FILE, BNO055.IMUPLUS_MODE, BNO055.UNITS,
            BNO055.AXIS_MAP_CONFIG, BNO055.AXIS_MAP_SIGN
        )
        imu.restore_calibration_profile(imu_calibration["profile"])
        print("Saved IMU calibration loaded.")
    except (OSError, ValueError, KeyError, TypeError):
        print("No valid saved IMU calibration.")
        calibrate_imu(
            imu, IMU_CALIBRATION_FILE, BNO055.IMUPLUS_MODE, BNO055.UNITS,
            BNO055.AXIS_MAP_CONFIG, BNO055.AXIS_MAP_SIGN
        )



if __name__ == "__main__":

    # IMU configuration/calibration may block, so it happens before scheduling.
    left_mot.disable()
    right_mot.disable()

    i2c = I2C(2, I2C.CONTROLLER, baudrate=400_000)
    imu = BNO055(i2c)
    startup_imu(i2c, imu)

    # imu now exists, so construct the task here rather than at global scope.
    race_task = RaceTrack(
                          user_task.read_sensor_values, calibration, SENSOR_POSITIONS_MM,
                          imu, bump_sensor, left_enc, right_enc,
                          left_omega_sp, right_omega_sp,
                          line_go, l_go, r_go,
                          race_start, race_done, race_error
                         )

    cotask.task_list.append(cotask.Task(
        left_mot_task.run(), name="left motor task", priority=2,
        profile=True, period=motor_period_ms
    ))
    cotask.task_list.append(cotask.Task(
        right_mot_task.run(), name="right motor task", priority=2,
        profile=True, period=motor_period_ms
    ))
    cotask.task_list.append(cotask.Task(
        user_task.run(), name="user task", priority=0,
        profile=True, period=user_period_ms
    ))
    cotask.task_list.append(cotask.Task(
        race_task.run(), name="race track", priority=1,
        profile=True, period=line_period_ms
    ))
    cotask.task_list.append(cotask.Task(
    button_start_task(), name="Blue Button Start", priority=1,
    profile=True, period=20
    ))

    try:
        while True:
            cotask.task_list.pri_sched()
    except KeyboardInterrupt:
        pass
    finally:
        line_go.value = False
        man_go.value = False
        l_go.value = False
        r_go.value = False
        left_mot.disable()
        right_mot.disable()
        print(cotask.task_list.profile())