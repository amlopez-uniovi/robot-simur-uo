from robot_simur_uo.capabilities import RANGE_SCAN
from robot_simur_uo.controllers import RandomNavigationController
from robot_simur_uo.webots import WebotsSimulation
from robot_simur_uo.utils.probabilistic_logodds_grid_map import (
    ProbabilisticLogOddsGridMap,
)


def run_random_navigation_mapping_demo(RobotClass):
    simulation = WebotsSimulation()
    robot = RobotClass(simulation)
    controller = RandomNavigationController(
        workspace_bounds=(-1.9, 1.9, -1.9, 1.9),
        linear_gain=0.8,
        steering_gain=2.5,
    )
    grid_map = ProbabilisticLogOddsGridMap(
        (-2.2, -2.2),
        (2.2, 2.2),
        resolution=0.1,
        empty_value=0.0,
        occupancy_factor=1.95,
        free_factor=-1.1,
    )

    required_capabilities = controller.required_capabilities | {RANGE_SCAN}
    robot.require_capabilities(required_capabilities, "La demo de mapeo")
    figure = None

    try:
        while simulation.step():
            if not robot.is_ready(required_capabilities):
                continue

            obstacle_points, free_points = (
                robot.get_lidar_manager().get_obstacle_points_xy()
            )
            pose = robot.get_pose()
            grid_map.update(obstacle_points, free_points, pose.to_tuple())
            figure = grid_map.visualize(fig=figure)

            linear_speed, angular_speed = controller.update(robot)
            robot.set_drive_command(linear_speed, angular_speed)
    finally:
        robot.cleanup()
