from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor, ColorSensor, UltrasonicSensor, ForceSensor
from pybricks.parameters import Button, Color, Direction, Port, Side, Stop
from pybricks.robotics import DriveBase
from pybricks.tools import wait, StopWatch, hub_menu, run_task, multitask

hub = PrimeHub()

voltage = hub.battery.voltage()
hub_battery = float (int((voltage / 8300) * 100))
print('Battery:', hub_battery, '%')

left_motor = Motor(Port.B, Direction.COUNTERCLOCKWISE)
right_motor = Motor(Port.A)
c_motor = Motor(Port.C)
d_motor = Motor(Port.D)

driving_base = DriveBase(left_motor, right_motor, wheel_diameter=62.4, axle_track=96)
c_motor.control.limits(speed=2000)
d_motor.control.limits(speed=2000)
