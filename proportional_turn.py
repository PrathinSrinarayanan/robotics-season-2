def gyro_turn(target_angle):

    # --- Tuning constants ---
    kp = 1.5            # proportional gain. raise for faster turns, lower for more accurate ones
    min_speed = 40      # minimum motor speed so the robot doesn't stall near the target
    max_speed = 250     # speed cap, so big errors don't send it flying

    """Turn in place to an absolute yaw heading using a P controller."""
    hub.imu.reset_heading(0)
    # OBVIOUSLY need to do ts

    while True:
        error = target_angle - hub.imu.heading()

        # finish the turn when it's within 0.5 deg of the yaw
        if abs(error) <= 0.5:
            break

        # speed scales with how far off we are.
        speed = kp * error

        # Clamp to a max so large errors don't overspeed.
        if speed > max_speed:
            speed = max_speed
        # if speed is too fast turning right, cap it to the max_speed input.
        elif speed < -max_speed:
            speed = -max_speed
        # and if speed is too fast turning left, cap it to the -max_speed input.

        # Enforce a minimum speed so we still move when error is small.
        if 0 < speed < min_speed:
            speed = min_speed
        # if speed is too slow turning right, cap it to the min_speed input.
        elif -min_speed < speed < 0:
            speed = -min_speed
        # and if speed is too slow turning left, cap it to the -min_speed input.

        # wheels spin opposite directions.
        left_motor.run(speed)
        right_motor.run(-speed)

        wait(10)   # small loop delay so the yaw can update

    # stop completely
    left_motor.brake()
    right_motor.brake()
