from robot_simur_uo.webots import WebotsSimulation


def run_skeleton_demo(RobotClass):
    """Hace avanzar lentamente el robot hasta que termina la simulación."""

    simulation = WebotsSimulation()
    robot = RobotClass(simulation)

    try:
        while simulation.step():
            robot.set_drive_command(0.1, 0.0)
    finally:
        robot.cleanup()
