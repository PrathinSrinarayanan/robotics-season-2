def drive_straight(speed, distance, target_heading):
    # kp represents how hard the robot reacts to the inital error
    kp = 4
    # ki represents how hard we have to react to the persistent drift (like if a wheel drags)
    ki = 0.05
    # kd represents how hard to react to future errors
    kd = 10

    left_motor.reset_angle(0)
    right_motor.reset_angle(0)
    hub.imu.reset_heading(0)
    # resets all angles before the loop

    deg_per_mm = 360 / (math.pi * 62.4)
    # calculates how much the wheel has to turn for 1 mm driving straight
    target_deg = distance * deg_per_mm
    # multiplies that variable times how many mm the robot needs to drive

    while abs(right_motor.angle()) + abs(left_motor.angle()) / 2 <= target_deg:
    # this loop has the avg distance traveled by both motors, and the loop keeps running until it reaches the target distance degrees
    
    error = target_heading - hub.imu.heading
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
