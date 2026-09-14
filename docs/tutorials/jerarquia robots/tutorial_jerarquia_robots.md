
# Guía didáctica: jerarquía de robots y capacidades

> ![Diagrama UML de la jerarquía de robots](robot_hierarchy.png)
>
> El objetivo es aprender, desde cero, a **usar** y **extender** la jerarquía.

---

## 1) Objetivos de aprendizaje
- Controlar un robot diferencial mediante una **API estable** (simulador u hardware).
- Entender la separación entre **interfaz** (qué) e **implementación** (cómo).
- Distinguir el robot de la simulación síncrona que hace avanzar el tiempo.
- Extender la jerarquía creando nuevas clases concretas.
- Reconocer qué capacidades requiere un controlador antes de ejecutarlo.

---

## 2) Mapa mental de capas (sin repetir el UML)

1. **`IRobotBase`**: pose, actuación, parada, capacidades y disponibilidad de datos.
2. **`IDifferentialRobot`**: especialización para robots de **tracción diferencial**. Convierte un comando de avance y giro en una velocidad para las ruedas de cada lado; sirve tanto para un e-puck de dos ruedas como para un RosBot de cuatro.
3. **`ISynchronousSimulation`**: contrato mínimo de un simulador que avanza mediante `step()`.
4. **`WebotsSimulation`**: implementación síncrona que posee la instancia de Webots y controla el tiempo.
5. **`WebotsDifferentialRobotWithLidarGpsCompass`**: acceso común a los dispositivos Webots del curso, sin controlar el tiempo.
6. **Clases concretas** (`RosBot`, `EPuck`): motores y sensores específicos de cada modelo.

**Regla de oro:** programa contra **interfaces**; cambia de robot sin tocar tu lógica de control.

---

## 3) Sensores y capacidades no son lo mismo

Los sensores describen el dispositivo físico. Las capacidades describen la
información o actuación que puede utilizar un algoritmo.

| Sensores del robot | Capacidad resultante |
|---|---|
| GPS + brújula | `pose_2d` |
| LiDAR | `range_scan` |
| Motores diferenciales | `differential_drive` |
| Encoders de rueda | `wheel_odometry` |

Puede consultarse un robot directamente:

```python
print(robot.get_sensor_types())
print(robot.get_capabilities())
```

Los controladores publican su contrato mediante `required_capabilities`:

```python
print(ReactiveNavigationRangeScanController.required_capabilities)
```

La compatibilidad se comprueba una sola vez, antes del bucle:

```python
from robot_simur_uo.controllers import ReactiveNavigationRangeScanController
from robot_simur_uo.webots import RosBot, WebotsSimulation

simulation = WebotsSimulation()
robot = RosBot(simulation)
controller = ReactiveNavigationRangeScanController()
controller.check_compatibility(robot)

while simulation.step():
    if not robot.is_ready(controller.required_capabilities):
        continue

    drive_speed, steering_speed = controller.update(robot)
    robot.set_drive_command(drive_speed, steering_speed)
```

Si falta una capacidad, la ejecución se detiene con un mensaje que identifica
el controlador, el robot y las capacidades ausentes.

`is_ready()` cumple una función diferente: confirma que ya pueden usarse los
datos. En Webots esto ocurre dentro del bucle, después de `step()`. En un futuro
adaptador ROS 2 devolverá `False` hasta que hayan llegado los primeros mensajes
de los sensores necesarios.

---

## 4) La simulación síncrona hace avanzar el tiempo

El robot no decide cuándo se ejecuta el algoritmo. El controlador tampoco
avanza la simulación. El código de entrada conecta ambos elementos:

```python
while simulation.step():                     # Webots o CoppeliaSim
    if robot.is_ready(controller.required_capabilities):
        linear_speed, angular_speed = controller.update(robot)
        robot.set_drive_command(linear_speed, angular_speed)
```

En Webots, `simulation` será una instancia de `WebotsSimulation`. Un futuro
adaptador de CoppeliaSim implementará el mismo contrato síncrono. Cuando se
incorpore ROS 2, los callbacks almacenarán las últimas lecturas y un
temporizador invocará las mismas dos últimas líneas: ROS no necesita una
simulación síncrona ni habrá que modificar el controlador.

---


## 5) Inicio rápido (5 min)

### La demo `_skeleton_demo`: tu plantilla para nuevos proyectos

La carpeta `webots_demos/_skeleton_demo` es una **plantilla mínima y funcional** para crear tus propios experimentos o prácticas con robots diferenciales en Webots. Incluye:

- Un mundo `.wbt` listo para usar (con EPuck y RosBot)
- Controladores de ejemplo para ambos robots (`skeleton_controller.py`, `epuck_skeleton_controller.py`, `rosbot_skeleton_controller.py`)
- Estructura de carpetas y archivos recomendada

#### ¿Cómo se usa?
1. **Copia la carpeta** `_skeleton_demo` dentro de `webots_demos` y renómbrala según tu proyecto (por ejemplo, `mi_nueva_demo/`).
2. Renombra los controladores y el mundo si lo deseas.
3. Modifica el código del controlador para implementar tu lógica, usando la jerarquía de robots (por ejemplo, `from robot_simur_uo.webots.epuck_robot import EPuck`).
4. Abre el mundo en Webots y selecciona el controlador correspondiente para cada robot.

#### ¿Por qué es útil?
- Garantiza que **todas las demos** sigan la misma estructura y buenas prácticas.
- Permite empezar desde una base funcional, sin errores de configuración.
- Facilita la integración con la jerarquía de robots y la reutilización de código.

#### Integración en `webots_demos`
La carpeta `_skeleton_demo` está pensada para **no ser modificada directamente**. Siempre crea una copia antes de trabajar. Así, si necesitas empezar otro proyecto, tendrás siempre una plantilla limpia y actualizada.
