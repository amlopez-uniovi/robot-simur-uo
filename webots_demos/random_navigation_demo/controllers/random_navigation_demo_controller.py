from robot_simur_uo.controllers import RandomNavigationController


def run_random_navigation_demo(RobotClass):
    robot = RobotClass()
    controller = RandomNavigationController(
        workspace_bounds=(-1.9, 1.9, -1.9, 1.9),
        linear_gain=0.8,
        steering_gain=2.5,
    )
    controller.check_compatibility(robot)

    try:
        while robot.step() != -1:
            if not robot.is_ready(controller.required_capabilities):
                continue

            linear_speed, angular_speed = controller.update(robot)
            robot.set_drive_command(linear_speed, angular_speed)
    finally:
        robot.cleanup()
