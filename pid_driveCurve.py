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
