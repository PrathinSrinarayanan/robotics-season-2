from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor, ColorSensor
from pybricks.parameters import Direction, Port, Stop, Color
from pybricks.robotics import DriveBase
from pybricks.tools import wait, StopWatch, run_task, multitask, hub_menu

hub = PrimeHub()



left_motor = Motor(Port.E, Direction.COUNTERCLOCKWISE)
right_motor = Motor(Port.F)
c_motor = Motor(Port.C)
d_motor = Motor(Port.D)
right_clr_sensor = ColorSensor(Port.B)
left_clr_sensor = ColorSensor(Port.A)





drive_base = DriveBase(left_motor, right_motor, wheel_diameter=56, axle_track=79)
drive_base.use_gyro(True)
c_motor.control.limits(speed=2000)
d_motor.control.limits(speed=2000)

drive_base.distance_control.pid(kp=10000, ki=0, kd=10, integral_rate=100)
drive_base.heading_control.pid(kp=10000, ki=0, kd=10, integral_rate=100)

left_clr_sensor.lights.off()
right_clr_sensor.lights.off()

async def driveStraight(distance_mm, speed_mmps):
    drive_base.settings(straight_speed=speed_mmps)
    await drive_base.straight(distance_mm, then=Stop.HOLD)

async def turnRight(angle_deg, turn_rate_degps):
    drive_base.settings(turn_rate=turn_rate_degps)
    await drive_base.turn(angle_deg, then=Stop.HOLD)

async def turnLeft(angle_deg, turn_rate_degps):
    drive_base.settings(turn_rate=turn_rate_degps)
    await drive_base.turn(-angle_deg, then=Stop.HOLD)

async def driveCurve(angle, radius_mm, speed_mmps):
    drive_base.settings(straight_speed=speed_mmps)
    await drive_base.curve(radius_mm, angle, then=Stop.HOLD)
    def is_purple(sensor):
        c = sensor.hsv()
        return hue_min <= c.h <= hue_max and c.s >= min_sat

    drive_base.drive(speed_mmps, 0)          # non-blocking, don't await
    while True:
        left_purple = is_purple(left_clr_sensor)
        right_purple = is_purple(right_clr_sensor)
        if (left_purple and right_purple) if both else (left_purple or right_purple):
            break
        await wait(10)                       # lets other tasks run
    drive_base.brake()                       # stop right away instead of coasting

# when going backwards make sure to put negative speed NOT distance

async def run2():
    await driveStraight(200, 400)
    await turnRight(38, 250)
    await driveStraight(390, 400)
    await turnLeft(38, 200)
    await driveStraight(20, 200)
    await driveStraight(290, 250)
    await driveStraight(-20, 200)
    await driveStraight(50, 200)
    await wait(100)
    await driveStraight(-20, 200)
    await driveStraight(20, 200)
    await wait(100)
    await driveStraight(-20, 200)
    await driveStraight(20, 200)
    await wait(100)
    await driveStraight(-30, 200)
    await d_motor.run_angle(300, 80)
    await turnRight(30, 200)
    await driveStraight(-40, 200)
    await d_motor.run_angle(-300, 80)
    await driveStraight(-700, 600)
    await turnRight(40, 200)
    await driveStraight(-200, 400)

async def idkrun():
    await driveStraight(700, 500)
    await d_motor.run_angle(300, 250)
    await turnLeft(45, 250)
    await driveStraight(50, 150)
    await c_motor.run_angle(100, 150)
    await d_motor.run_angle(-600, 250)
    await driveStraight(-50, 150)
    await turnRight(45, 250)
    await driveStraight(-650, 500)

run_task(idkrun())
