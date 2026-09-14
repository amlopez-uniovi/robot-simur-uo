from robot_simur_uo.controllers import NavigationController
from robot_simur_uo.webots import WebotsSimulation


def run_navigation_demo(RobotClass):
    simulation = WebotsSimulation()
    robot = RobotClass(simulation)
    controller = NavigationController(linear_gain=1.0, steering_gain=2.0)
    controller.set_target(-1.0, 0.5, tol=0.1)
    controller.check_compatibility(robot)

    try:
        while simulation.step():
            if not robot.is_ready(controller.required_capabilities):
                continue

            linear_speed, angular_speed = controller.update(robot)
            robot.set_drive_command(linear_speed, angular_speed)

            pose = robot.get_pose()
            if controller.is_target_reached(pose.x, pose.y):
                break
    finally:
        robot.cleanup()
