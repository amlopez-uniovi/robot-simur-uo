def run_skeleton_demo(RobotClass):
    """Hace avanzar lentamente el robot hasta que termina la simulación."""

    robot = RobotClass()

    try:
        while robot.step() != -1:
            robot.set_drive_command(0.1, 0.0)
    finally:
        robot.cleanup()
