def run_controller_name(RobotClass):
    robot = RobotClass()

    try:
        while robot.step() != -1:
            if not robot.is_ready():
                continue

            robot.move_forward(speed=0.1)
    finally:
        robot.cleanup()
