from robot_simur_uo.controllers import WaypointNavigationController
from robot_simur_uo.webots import WebotsSimulation


def run_waypoint_navigation_demo(RobotClass):
    simulation = WebotsSimulation()
    robot = RobotClass(simulation)
    waypoints = [
        (0.0, 0.0),
        (1.0, 0.0),
        (1.0, 1.0),
        (0.0, 1.0),
        (-1.0, 1.0),
        (-1.0, 0.0),
        (-1.0, -1.0),
        (0.0, -1.0),
        (1.0, -1.0),
    ]
    controller = WaypointNavigationController(
        waypoints,
        goal_tolerance=0.2,
        linear_gain=0.8,
        steering_gain=1.5,
        lookahead_distance=0.25,
        cycle_waypoints=True,
    )
    controller.check_compatibility(robot)

    try:
        while simulation.step():
            if not robot.is_ready(controller.required_capabilities):
                continue

            linear_speed, angular_speed = controller.update(robot)
            robot.set_drive_command(linear_speed, angular_speed)
    finally:
        robot.cleanup()
