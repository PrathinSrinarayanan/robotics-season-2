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

async def driveUntilPurple(speed_mmps, both=False, hue_min=240, hue_max=290, min_sat=30):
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

# this one does keystone species and knocks down the door. 
async def run2():
    await driveStraight(285, 300)
    await turnLeft(50, 250)
    await driveStraight(130, 200)
    await d_motor.run_angle(50, 35)
    await driveStraight(-150, 200)
    await multitask(
        turnRight(50, 250),
        d_motor.run_angle(50, 45)
    )
    await driveStraight(400, 300)
    await turnRight(45, 200)
    await driveStraight(20, 200)
    await c_motor.run_angle(200, 200)
    await c_motor.run_angle(200, -200)
    await driveStraight(-100, 200)
    await turnRight(45, 200)
    await driveStraight(-320, 250)
    await turnLeft(45, 200)
    await multitask(
        driveStraight(180, 90),
        d_motor.run_angle(100, -100)
    )
    await driveStraight(-45, 200)
    await d_motor.run_angle(350, 150)
    await turnRight(90, 300)
    await driveStraight(400, 300)
    await turnRight(45, 200)
    await driveStraight(380, 600)
    

async def run4():
    await driveStraight(620, 500)
    await turnRight(90, 200)
    await driveStraight(250, 250)
    await turnLeft(90, 200)
    await driveStraight(70, 250)
    await multitask(
        d_motor.run_angle(300, -350),
        c_motor.run_angle(90, 90),
        race=False
    )
    await driveStraight(-70, 250)
    await d_motor.run_angle(300, 250)


async def run3():
    await driveStraight(400, 300)
    await turnRight(17, 90)

    await driveStraight(50, 200)

    await d_motor.run_angle(100, 65)
    await driveStraight(-150, 300)

    await turnRight(30, 90)
    await d_motor.run_angle(-90, 100)
    await multitask(
        turnLeft(57, 90),
        d_motor.run_angle(90, 150),
        race=False
    )
    await c_motor.run_until_stalled(300)
    await driveStraight(125, 100)
    await turnRight(40, 200)
    await turnLeft(30, 100)
    await driveStraight(-400, 400)
    
    # await multitask (
    #     driveStraight(-275, 300),
    #     c_motor.run_angle(100, 270)
    # )



    #--------------Dont delete pls-------------------------------#
    # await wait(5000)
    # await driveStraight(500, 300)
    # await turnRight(20, 200)
    # await driveStraight(-100, 600)
    # await turnLeft(50, 130)
    # await driveStraight(220, 250)
    # await driveStraight(40, 100)
    # await c_motor.run_angle(-200, 200)
    # await turnRight(110, 200)
    # await driveStraight(-100, 100)
    # await c_motor.run_angle(200, 280)
    # await turnRight
    # await driveStraight(30, 100)
    # await c_motor.run_angle(1000, -200)
    # await driveStraight(-150, 300)
    # await turnRight(60, 100)
    # await driveStraight(600, 400)



async def run0():
    await driveStraight(-450, 400)
    await driveStraight(400, 400)
    await turnLeft(120, 200)
    await d_motor.run_angle(250,-250)
    await driveStraight(330, 400)
    await turnLeft(16, 90)
    await driveStraight(90, 100)
    await d_motor.run_until_stalled(250)
    await multitask(
        d_motor.run_angle(30, 55),
        driveStraight(-90,-100),
        race = False
    )
    await turnLeft(50, 100)
    await multitask(
    driveStraight(400,200),
    d_motor.run_angle(250,-100),
    c_motor.run_angle(300, 200),
    race=False
    )
    await turnLeft(33, 100)
    await driveStraight(135, 120)
    await c_motor.run_angle(-300, 200)
    await driveStraight(-205, 300)
    await turnRight(60, 100)
    await driveStraight(-590, 800)

async def run1():
    await driveStraight(-600, 600)
    await driveStraight(600, 600)
    drive_base.use_gyro(False)
    await wait(2500)
    drive_base.use_gyro(True)
    await multitask(
        driveStraight(690, 600),
        d_motor.run_angle(-200, 250)
    )
    # await driveStraight(20, 100)
    await d_motor.run_angle(2000, 260)
    await d_motor.run_angle(1000, -270)
    await d_motor.run_angle(2000, 240)
    await d_motor.run_angle(1000, -240)
    await driveStraight(-110, 500)
    await turnRight(90, 250)
    await driveStraight(220, 500)
    await turnLeft(90, 250)
    await driveStraight(270, 100)
    # await driveStraight(-40, 200)
    # await turnRight(12, 200)
    await d_motor.run_angle(400, 90)
    await turnRight(15, 200)
    # await driveStraight(-150, 300)
    # await turnRight(30, 200)
    # await driveStraight(400, 500)

    # await driveStraight(-180, 300)
    # await turnRight(35, 200)
    # await driveStraight(-370, 500)
    # await turnRight(48, 270)
    # await driveStraight(700, 500)
    # await turnRight(28, 200)
    # await driveStraight(530, 600)


async def runN():
    await driveStraight(840, 500)
    await d_motor.run_angle(-600, 2000)
    

selected = hub_menu('0','1',"2", "3", "4", "N")
if selected == '1':
    run_task(run1())
if selected == "0":
    run_task(run0())
if selected == "2":
    run_task(run2())
if selected == "3":
    run_task(run3())
if selected == "4":
    run_task(run4())
if selected == "N":
    run_task(runN())
