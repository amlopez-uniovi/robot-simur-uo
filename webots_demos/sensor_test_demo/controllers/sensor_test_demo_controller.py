from robot_simur_uo.webots import WebotsSimulation


def print_sensor_values(robot):
    """Muestra una lectura sencilla de cada sensor disponible."""
    pose = robot.get_pose()
    print("Pose:", pose)

    scan = robot.get_range_scan()
    print("Puntos del LiDAR:", len(scan))

    if hasattr(robot, "get_distance_sensor_values"):
        print("Sensores de distancia:", robot.get_distance_sensor_values())

    if hasattr(robot, "get_position_sensor_values"):
        print("Encoders:", robot.get_position_sensor_values())

    if hasattr(robot, "get_accelerometer_values"):
        print("Acelerómetro:", robot.get_accelerometer_values())
        print("Giroscopio:", robot.get_gyro_values())
        print("Brújula IMU:", robot.get_imu_compass_values())

    if hasattr(robot, "get_rgb_image"):
        image = robot.get_rgb_image()
        if image:
            height = len(image)
            width = len(image[0])
            print("Imagen RGB:", width, "x", height)

    if hasattr(robot, "get_depth_image"):
        depth_image = robot.get_depth_image()
        if depth_image:
            height = len(depth_image)
            width = len(depth_image[0])
            print("Imagen de profundidad:", width, "x", height)


def run_sensor_test_demo(RobotClass):
    """Lee los sensores mientras prueba avance, giro y parada."""
    simulation = WebotsSimulation()
    robot = RobotClass(simulation)
    iteration = 0

    try:
        while simulation.step():
            if not robot.is_ready():
                continue

            iteration += 1

            if iteration <= 50:
                robot.move_forward(speed=0.1)
            elif iteration <= 100:
                robot.turn_left(speed=0.5)
            else:
                break

            if iteration % 25 == 0:
                print_sensor_values(robot)
    finally:
        robot.cleanup()
