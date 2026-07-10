from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor, ColorSensor, UltrasonicSensor, ForceSensor
from pybricks.parameters import Button, Color, Direction, Port, Side, Stop
from pybricks.robotics import DriveBase
from pybricks.tools import wait, StopWatch, hub_menu, run_task, multitask
import math, umath

hub = PrimeHub()

voltage = hub.battery.voltage()
hub_battery = float(int((voltage / 8300) * 100))
print('Battery:', hub_battery, '%')

left_motor = Motor(Port.B, Direction.COUNTERCLOCKWISE)
right_motor = Motor(Port.A)
c_motor = Motor(Port.C)
d_motor = Motor(Port.D)

driving_base = DriveBase(left_motor, right_motor, wheel_diameter=62.4, axle_track=96)
c_motor.control.limits(speed=2000)
d_motor.control.limits(speed=2000)


def drive_curve(angle, radius, speed):
    kp = 2.5
    ki = 0.02
    kd = 1.2
    # lowered kd a lot (10 -> 1.2) to stop derivative kick from noise
    # lowered kp slightly and ki slightly to match

    left_motor.reset_angle(0)
    right_motor.reset_angle(0)
    hub.imu.reset_heading(0)

    axle_track = 96
    wheel_circumference = math.pi * 62.4
    deg_per_mm = 360 / wheel_circumference

    center_arc_length = math.radians(angle) * abs(radius)
    target_deg = center_arc_length * deg_per_mm

    inner_radius = abs(radius) - axle_track / 2
    outer_radius = abs(radius) + axle_track / 2
    speed_ratio = inner_radius / outer_radius

    integral = 0
    last_error = 0
    integral_limit = 20
    # clamp integral so it can't build up a huge backlog (windup) -> overshoot

    while (abs(right_motor.angle()) + abs(left_motor.angle())) / 2 <= target_deg:

        progress = ((abs(right_motor.angle()) + abs(left_motor.angle())) / 2) / target_deg

        # ramp speed down near the end of the curve so momentum doesn't
        # carry you past the target heading when you brake
        if progress > 0.8:
            current_speed = speed * (1 - (progress - 0.8) / 0.2 * 0.5)
            # scales speed down to 50% over the last 20% of the curve
        else:
            current_speed = speed

        target_heading = progress * angle
        error = target_heading - hub.imu.heading()

        integral += error
        integral = max(-integral_limit, min(integral_limit, integral))
        # clamp

        derivative = error - last_error
        correction = (kp * error) + (kd * derivative) + (ki * integral)

        if radius >= 0:
            right_speed = current_speed * speed_ratio
            left_speed = current_speed
        else:
            left_speed = current_speed * speed_ratio
            right_speed = current_speed

        right_motor.dc(right_speed - correction)
        left_motor.dc(left_speed + correction)

        wait(10)
        last_error = error

    right_motor.brake()
    left_motor.brake()

def acc_turn(target_angle):

    kp = 3.0

    max_speed = 600
    tolerance = 0.5

    hub.imu.reset_heading(0)
    wait(100)

    while True:

        error = target_angle - hub.imu.heading()

        if abs(error) <= tolerance:
            break

        speed = kp * error

        # Clamp only the maximum speed
        if speed > max_speed:
            speed = max_speed
        elif speed < -max_speed:
            speed = -max_speed

        # Let it slow almost to a crawl
        if abs(speed) < 10:
            speed = 10 if speed > 0 else -10

        left_motor.run(speed)
        right_motor.run(-speed)

        print("Heading:", hub.imu.heading(), " Error:", error, " Speed:", speed)

        wait(10)

    left_motor.hold()
    right_motor.hold()

# Don't forget to import umath and math!!!!!!!!

def drive_straight(speed, distance, target_heading):
    # kp represents how hard the robot reacts to the inital error
    kp = 5.5
    # ki represents how hard we have to react to the persistent drift (like if a wheel drags)
    ki = 0.05
    # kd represents how hard to react to future errors
    kd = 9

    left_motor.reset_angle(0)
    right_motor.reset_angle(0)
    hub.imu.reset_heading(0)
    # resets all angles before the loop

    integral = 0
    last_error = 0
    # set some variables for the loop ahead

    deg_per_mm = 360 / (math.pi * 62.4)
    # calculates how much the wheel has to turn for 1 mm driving straight
    target_deg = distance * deg_per_mm
    # multiplies that variable times how many mm the robot needs to drive

    while abs(right_motor.angle()) + abs(left_motor.angle()) / 2 <= target_deg:
    # this loop has the avg distance traveled by both motors, and the loop keeps running until it reaches the target distance degrees
        print(hub.imu.heading())

        error = target_heading - hub.imu.heading()
        derivative = error - last_error
        # current error - the error from last loop, this tells if the error is getting bigger or smaller and how fast. doesn't just react to where it is, also reacts to where it's going
        integral += error
        # even if the errors are tiny, the integral variable has to add all errors in the single drive_straight program, and adds to the correction.
        correction = (kp * error) + (derivative * kd) + (integral * ki)
        # initial error + whatever wrong happens in the future + accumulation of persistent drift.

        right_motor.dc(speed - correction)
        left_motor.dc(speed + correction)
        # apply correction to both motors
        wait(10)
        last_error = error
        # this resets the derivative so we can calculate it again in the beginning of the next loop
        left_motor.brake()
        right_motor.brake()
    
    if abs(hub.imu.heading()) <= 0.1:
        print('PID calibrated!')
    elif abs(hub.imu.heading()) <= 1:
        print('Not far off, but still needs to be calibrated. Tweak one of the variables.')
    elif abs(hub.imu.heading()) > 1:
        print('Charge the robot or change the variables. It is,'+hub_battery+'%')

#30
#40
#50
#60
#70
