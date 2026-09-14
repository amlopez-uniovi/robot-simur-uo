from robot_simur_uo.controllers import PotentialFieldRangeScanController
from robot_simur_uo.webots import WebotsSimulation


def run_potential_field_navigation_demo(RobotClass):
    simulation = WebotsSimulation()
    robot = RobotClass(simulation)
    controller = PotentialFieldRangeScanController(
        linear_gain=1.0,
        steering_gain=2.0,
        attraction_gain=1.0,
        repulsion_gain=0.2,
        repulsion_threshold=2.0,
    )
    controller.set_target(1.9, 0.0)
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
