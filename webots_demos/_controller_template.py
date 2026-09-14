from robot_simur_uo.webots import WebotsSimulation


def run_controller_name(RobotClass):
    simulation = WebotsSimulation()
    robot = RobotClass(simulation)

    try:
        while simulation.step():
            if not robot.is_ready():
                continue

            robot.move_forward(speed=0.1)
    finally:
        robot.cleanup()
