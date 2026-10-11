await multitask(
        driveStraight(-60, 235, 0),
        d_motor.run_angle(90, -200)
    )
    await wait(10)
    await driveStraight(-30, 60, 0)
    await driveStraight(-70, 50, 0)
    await driveStraight(60, 190, 0)
    await accTurn(205)
    await multitask(
        driveStraight(60, 300, 0),
        d_motor.run_angle(200, -190)
    )
    await accTurn(82)
    await driveStraight(40, 80, 0)
    await multitask(
        d_motor.run_angle(150, 70),
        driveStraight(-40, 70, 0)
    )
