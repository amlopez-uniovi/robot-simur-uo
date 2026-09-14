"""
Interfaz base para todos los tipos de robots.

Define los métodos comunes que deben implementar todas las clases de robot.
"""

from abc import ABC, abstractmethod
from typing import Iterable, FrozenSet
from ..utils.coordinates import RobotPose
import math


class IRobotBase(ABC):
    """
    Interfaz base para todos los robots.
    
    Define los métodos comunes que deben implementar todas las clases de robot
    independientemente de su tipo de locomoción.
    
    Implementa directamente la gestión de pose que es común para todos los robots.
    """
    
    def __init__(self):
        """Inicializa el robot con pose y estado básico."""
        self.pose = RobotPose(0.0, 0.0, 0.0)
        self.capabilities = set()
        self.sensor_types = set()

    def get_capabilities(self) -> FrozenSet[str]:
        """Devuelve las capacidades funcionales disponibles en el robot."""
        return frozenset(self.capabilities)

    def get_sensor_types(self) -> FrozenSet[str]:
        """Devuelve los tipos de sensores físicos incorporados al robot."""
        return frozenset(self.sensor_types)

    def supports(self, required_capabilities: Iterable[str]) -> bool:
        """Indica si el robot ofrece todas las capacidades solicitadas."""
        return set(required_capabilities).issubset(self.capabilities)

    def require_capabilities(
        self,
        required_capabilities: Iterable[str],
        consumer_name: str = "El componente",
    ) -> None:
        """Comprueba compatibilidad y explica claramente cualquier carencia."""
        missing = set(required_capabilities) - self.capabilities
        if missing:
            missing_text = ", ".join(sorted(missing))
            raise RuntimeError(
                f"{consumer_name} no es compatible con {type(self).__name__}. "
                f"Faltan las capacidades: {missing_text}."
            )
    
    # Métodos implementados (comunes para todos los robots)
    @abstractmethod
    def get_pose(self) -> RobotPose:
        """
        Obtiene la pose actual del robot.
        
        Returns:
            Pose actual del robot
        """
        return self.pose  # Valor por defecto, puede ser sobrescrito por subclases

    @abstractmethod
    def set_pose(self, pose: RobotPose) -> None:
        """
        Establece la pose actual del robot.

        Args:
            pose: Nueva pose del robot
        """
        self.pose = pose

    
    @abstractmethod
    def set_drive_command(self, forward_speed: float, steering_speed: float) -> None:
        """
        Establece la velocidad de avance y dirección simultáneamente (interfaz principal).
        
        Args:
            forward_speed: Velocidad lineal (m/s)
            steering_speed: Velocidad de dirección (rad/s)
        """
        pass
        self.forward_speed = forward_speed  # Velocidad lineal actual (m/s)
        self.steering_speed = steering_speed  # Velocidad de dirección actual (rad/s)

    
    def stop(self) -> None:
        """Detiene el robot."""
       
        self.set_drive_command(0.0, 0.0)
    
    def cleanup(self) -> None:
        """Limpieza del robot."""
        self.stop()

    
    def log_devices(self, to_terminal: bool = True, to_file: str = None) -> None:
        """
        Registra información de dispositivos del robot.
        
        Las subclases deben sobrescribir este método para generar información específica
        y almacenarla en self.log_message, luego llamar a este método base para manejar
        la salida a terminal y archivo.
        
        Args:
            to_terminal: Si True, imprime a la terminal
            to_file: Si se especifica, escribe al archivo indicado
        """
        import time
        import os
        import math
        
        # Si no hay mensaje generado por la subclase, crear uno básico
        if not hasattr(self, 'log_message') or not self.log_message:
            timestamp = time.strftime("%Y-%m-%d %H:%M:%S")
            self.log_message = f"=== Robot Device Log - {timestamp} ===\nNo specific device information available.\n" + "=" * 70
        
        # Salida a terminal
        if to_terminal:
            print(self.log_message)
            
        # Salida a archivo con manejo avanzado
        if to_file:
            try:
                # Generar timestamp para operaciones de archivo
                timestamp = time.strftime("%Y-%m-%d %H:%M:%S")
                
                # Verificar si el archivo existe
                file_exists = os.path.exists(to_file)
                
                # Crear directorio padre si no existe
                if os.path.dirname(to_file):  # Solo si hay un directorio padre
                    os.makedirs(os.path.dirname(to_file), exist_ok=True)
                
                # Escribir al archivo (crear o añadir)
                with open(to_file, 'a', encoding='utf-8') as f:
                    # Si es un archivo nuevo, agregar cabecera
                    if not file_exists:
                        f.write(f"=== Robot Device Log File Created - {timestamp} ===\n")
                        f.write(f"Log file: {to_file}\n")
                        f.write("=" * 70 + "\n\n")
                    
                    f.write(f"{self.log_message}\n\n")
                
                # Informar sobre la operación realizada
                if to_terminal:
                    if file_exists:
                        print(f"✅ Log añadido al archivo existente: {to_file}")
                    else:
                        print(f"✅ Archivo de log creado: {to_file}")
                        
            except Exception as e:
                if to_terminal:
                    print(f"❌ Error escribiendo al archivo {to_file}: {e}")
                    
        # Limpiar el mensaje después de usarlo (opcional)
        self.log_message = ""
        
    # Implementación de métodos de movimiento 
    def move_forward(self, speed=2.0):
        """Mover el robot hacia adelante"""
        self.set_drive_command(speed, 0.0)
    
    def move_backward(self, speed=2.0):
        """Mover el robot hacia atrás"""
        self.set_drive_command(-speed, 0.0)

    def turn_left(self, speed=2.0):
        """Girar el robot a la izquierda"""
        self.set_drive_command(0.0, speed)
    
    def turn_right(self, speed=2.0):
        """Girar el robot a la derecha"""
        self.set_drive_command(0.0, -speed)
                    
    # Métodos abstractos (deben ser implementados por las subclases)
    @abstractmethod
    def step(self, time_step=None) -> None:
        """
        Ejecuta un paso de simulación.
        
        Args:
            dt: Paso de tiempo en segundos
        """
        # Actualiza la pose del robot usando velocidades actuales y el paso de tiempo dt

        # Extraer la pose actual
        x, y, theta = self.pose.x, self.pose.y, self.pose.theta

        # Actualizar orientación
        theta_new = theta + self.steering_speed * time_step

        # Actualizar posición
        x_new = x + self.forward_speed * math.cos(theta) * time_step
        y_new = y + self.forward_speed * math.sin(theta) * time_step

        # Actualizar la pose
        self.pose = RobotPose(x_new, y_new, theta_new)
