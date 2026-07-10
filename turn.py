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
