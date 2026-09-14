# Arquitectura: robot, controlador y entorno de ejecución

La librería separa tres responsabilidades:

1. El **robot** ofrece sensores, pose y actuadores mediante una API estable.
2. El **controlador** toma el estado del robot y calcula un comando.
3. La **simulación síncrona**, cuando existe, hace avanzar el tiempo mediante
   `step()`.

Esta separación permite utilizar Webots ahora, incorporar CoppeliaSim como
otro simulador síncrono y añadir ROS 2 más adelante sin cambiar los algoritmos
de control ni la jerarquía general de robots.

El **Tutorial de jerarquía y capacidades**, incluido a continuación en esta
documentación, contiene el diagrama completo y actualizado.

## El contrato común del robot

`IRobotBase` contiene únicamente operaciones que tienen sentido tanto en un
simulador como en un robot físico:

- `get_pose()` para conocer la pose;
- `set_drive_command()` y `stop()` para actuar;
- `get_capabilities()` y `require_capabilities()` para comprobar compatibilidad;
- `is_ready()` para saber si ya existen datos válidos.

`step()` **no pertenece a `IRobotBase` ni a un robot Webots**. Pertenece a
`ISynchronousSimulation`, porque es la simulación completa —y no un robot
concreto— la que hace avanzar el tiempo.

Las capacidades opcionales añaden pequeños contratos. Por ejemplo, cualquier
robot que anuncie `range_scan` debe ofrecer:

```python
scan = robot.get_range_scan()
# scan contiene pares (distancia_en_metros, angulo_en_radianes)
```

El controlador no utiliza `LidarManager` ni objetos propios de Webots. Así, un
adaptador ROS 2 podrá devolver con el mismo método el último `LaserScan`
recibido, después de convertirlo al formato común.

## Simulaciones síncronas

`ISynchronousSimulation` define un único método fundamental:

```python
while simulation.step():
    # Un nuevo estado de la simulación está disponible.
    ...
```

`WebotsSimulation` implementa actualmente ese contrato. Es la propietaria de
la instancia `controller.Robot` de Webots y del `time_step`. Los adaptadores
`RosBot` y `EPuck` reciben la simulación en su constructor para acceder a sus
dispositivos, pero no pueden avanzarla.

Una futura `CoppeliaSimulation` podrá implementar el mismo método y
traducirlo a la API de paso síncrono de CoppeliaSim. Sus robots utilizarán esa
simulación de la misma forma, sin introducir `step()` en `IRobotBase`.

## Un ciclo de control independiente del entorno

Todos los controladores de navegación ofrecen la misma entrada:

```python
drive_speed, steering_speed = controller.update(robot)
robot.set_drive_command(drive_speed, steering_speed)
```

`update(robot)` lee la información necesaria y devuelve el comando, pero no
avanza el tiempo ni decide cuándo se ejecuta. Por eso el mismo controlador se
puede invocar desde diferentes entornos.

### Ejecución actual en Webots

```python
from robot_simur_uo.controllers import NavigationController
from robot_simur_uo.webots import RosBot, WebotsSimulation

simulation = WebotsSimulation()
robot = RosBot(simulation)
controller = NavigationController()
controller.set_target(1.0, 0.0)

controller.check_compatibility(robot)

while simulation.step():
    if not robot.is_ready(controller.required_capabilities):
        continue

    drive_speed, steering_speed = controller.update(robot)
    robot.set_drive_command(drive_speed, steering_speed)
```

Webots controla el tiempo: cada llamada a `simulation.step()` avanza la
simulación completa y actualiza los dispositivos de todos sus robots.

### Ejecución futura en ROS 2

No se incluye todavía una dependencia de ROS 2. El adaptador futuro seguirá
este funcionamiento:

```python
def lidar_callback(message):
    robot.store_range_scan(message)


def pose_callback(message):
    robot.store_pose(message)


def control_timer_callback():
    if not robot.is_ready(controller.required_capabilities):
        return

    drive_speed, steering_speed = controller.update(robot)
    robot.set_drive_command(drive_speed, steering_speed)
```

Los callbacks guardarán la última lectura recibida y un temporizador ejecutará
el control a una frecuencia fija. `set_drive_command()` publicará el mensaje de
velocidad correspondiente.

## Qué está preparado y qué se aplaza

Ya queda fijado el contrato que debe respetar un adaptador ROS 2:

- implementar las interfaces de robot existentes;
- declarar sus capacidades;
- almacenar la última lectura de cada sensor;
- sobrescribir `is_ready()` para distinguir «sensor configurado» de «primera
  lectura recibida»;
- implementar los accesos comunes, como `get_pose()` y `get_range_scan()`;
- publicar el comando desde `set_drive_command()`.

Se aplaza deliberadamente la implementación de `RosBot` para ROS 2 hasta que
se vaya a utilizar. De este modo no se incorporan ahora `rclpy`, mensajes ni
topics. ROS 2 no implementará `ISynchronousSimulation`: un temporizador o la
llegada de eventos será quien active el controlador.

## Regla para desarrollar nuevos controladores

Un controlador nuevo debe:

1. declarar `required_capabilities`;
2. implementar `update(robot)`;
3. acceder al robot solo mediante la API común asociada a esas capacidades;
4. devolver `(drive_speed, steering_speed)` sin llamar a `step()`.

El archivo de entrada de Webots conserva el bucle sobre
`simulation.step()` y aplica el comando. En CoppeliaSim se utilizará el mismo
patrón con otra simulación síncrona. En ROS 2, las mismas operaciones de control
se colocarán en el callback del temporizador.
