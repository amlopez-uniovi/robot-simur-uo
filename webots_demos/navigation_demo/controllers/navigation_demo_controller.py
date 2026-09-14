"""
Controlador base para la demo de navegación (EPuck y RosBot)
Estructura unificada: inicialización, bucle principal, sensores, control y logging
"""
from robot_simur_uo.controllers.navigation import NavigationController

def run_navigation_demo(RobotClass):
    """
    Ejecuta una demo de navegación básica para un robot dado.

    Args:
        RobotClass (type): Clase del robot a instanciar (debe implementar la interfaz de Webots).

    Ejemplo:
        >>> from navigation_demo_controller import run_navigation_demo
        >>> from robot_simur_uo.webots.epuck_robot import EPuck
        >>> run_navigation_demo(EPuck)
    """
    robot = RobotClass()
    controller = NavigationController(linear_gain=1.0, steering_gain=2.0)
    controller.check_compatibility(robot)
    controller.set_target(-1.0, 0.5, tol=0.1)
    iteration = 0
    print(f"Iniciando demo de navegación para {RobotClass.__name__}...")

    while robot.step() != -1:
        if not robot.is_ready(controller.required_capabilities):
            continue

        iteration += 1

        pose = robot.get_pose()
        current_x, current_y, current_angle = pose.x, pose.y, pose.theta
        
        if controller.is_target_reached(current_x, current_y):
            print("¡Objetivo alcanzado!")
            robot.set_drive_command(0.0, 0.0)
            break

        drive_speed, steering_speed = controller.update(robot)
        robot.set_drive_command(drive_speed, steering_speed)

        print(f"Posición: ({current_x:.2f}, {current_y:.2f}) → Destino: ({controller.target_x:.2f}, {controller.target_y:.2f})")
        print(f"Ángulo actual: {current_angle:.2f}, Comandos: Velocidad={drive_speed:.2f}, Velocidad giro={steering_speed:.2f}")

        if iteration % 100 == 0:
            robot.log_devices(to_terminal=True)

    robot.cleanup()
