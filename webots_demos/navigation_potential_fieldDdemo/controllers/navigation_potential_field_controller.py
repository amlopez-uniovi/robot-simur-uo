"""
Controlador base para la demo de test de sensores (EPuck y RosBot)
Estructura unificada: inicialización, bucle principal, lectura de sensores y logging
"""

from robot_simur_uo.controllers.potential_field_range_scan import (
    PotentialFieldRangeScanController,
)


def run_navigation_potential_field(RobotClass):
    """
    Ejecuta una demo de navegación con campos potenciales para un robot dado.

    Args:
        RobotClass (type): Clase del robot a instanciar (debe implementar la interfaz de Webots).

    Ejemplo:
        >>> from navigation_potential_field_controller import run_navigation_potential_field
        >>> from robot_simur_uo.webots.epuck_robot import EPuck
        >>> run_navigation_potential_field(EPuck)
    """
    robot = RobotClass()
    controller = PotentialFieldRangeScanController(linear_gain=1.0, steering_gain=2.0,
                                                   attraction_gain=1.0, repulsion_gain=2.0, repulsion_threshold=2)
    controller.check_compatibility(robot)
    # Destino fijo (puedes parametrizarlo)
    target_x, target_y = 1.9, 0.0
    controller.set_target(target_x, target_y)
    iteration = 0
    print("Iniciando demo...")

    while robot.step() != -1:
        if not robot.is_ready(controller.required_capabilities):
            continue

        iteration += 1
        # Obtener pose del robot usando método estándar
        pose = robot.get_pose()  # Devuelve RobotPose (x, y, theta)
        robot_x, robot_y, robot_theta = pose.x, pose.y, pose.theta
        print(f"[Iteración {iteration}] Pose: x={robot_x:.3f}, y={robot_y:.3f}, theta={robot_theta:.3f}")

        drive_speed, steering_speed = controller.update(robot)

        print(f"[Iteración {iteration}] Comandos: drive_speed={drive_speed:.3f}, steering_speed={steering_speed:.3f}")

        robot.set_drive_command(drive_speed, steering_speed)

        if controller.is_target_reached(robot_x, robot_y):
            print("¡Objetivo alcanzado!")
            robot.stop()
            break   
        
        #robot.log_devices(to_terminal=True)

        
    print("Demo finalizada. Limpiando recursos...")
    robot.cleanup()
    robot.stop()
