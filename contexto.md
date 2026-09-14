# Contexto de trabajo de `robot-simur-uo`

Este documento resume las decisiones tomadas durante la revisión y
estabilización docente de la librería. Su propósito es permitir que una futura
sesión de trabajo continúe desde este punto sin reconstruir toda la conversación
previa.

Última actualización: 14 de septiembre de 2026.

## Estado del repositorio

- Repositorio: `amlopez-uniovi/robot-simur-uo`.
- Rama definitiva: `main`.
- `main` local y `origin/main` quedaron sincronizadas tras la estabilización.
- Commit que consolida la arquitectura actual: `9458883` (`refactor: move step
  to synchronous simulation`).
- La rama temporal `stabilization/course-25-26` se integró mediante avance
  directo y se eliminó localmente.
- La rama experimental con la arquitectura avanzada se eliminó por decisión
  expresa. No debe recuperarse como puerta de entrada al curso.
- No se añadieron pruebas automáticas nuevas. En esta fase se acordó trabajar
  con comprobaciones manuales y verificaciones estáticas sencillas.

Al cerrar la estabilización quedaron cinco cambios locales sin confirmar en
archivos `.wbproj`. Solo contienen versión de Webots, disposición de paneles,
archivos abiertos y otras preferencias del editor:

```text
webots_demos/navigation_demo/worlds/.RosBot navigation world.wbproj
webots_demos/sensor_test_demo/worlds/.RosBot sensor test world.wbproj
webots_demos/sensor_test_demo/worlds/.epuck sensor test world.wbproj
webots_demos/waypoint_navigation_demo/worlds/.RosBot waypoint navigation world.wbproj
webots_demos/waypoint_navigation_demo/worlds/.epuck waypoint navigation world.wbproj
```

Estos cambios se conservaron en el ordenador, pero no se publicaron porque no
son funcionales ni docentes. Antes de una modificación futura hay que evitar
incluirlos accidentalmente en un commit.

## Objetivo pedagógico acordado

La librería debe servir como soporte de la asignatura y como base modificable
para ejercicios y trabajos finales. La prioridad no es construir un framework
industrial, sino mostrar con claridad los conceptos fundamentales:

1. un robot ofrece sensores y actuadores;
2. un controlador lee el robot y calcula una acción;
3. el entorno decide cuándo se ejecuta cada ciclo;
4. las capacidades permiten saber si robot y controlador son compatibles.

El código debe ser comprensible para estudiantes con poca experiencia en
Python. Deben preferirse clases pequeñas, listas, bucles y métodos explícitos.
Hay que evitar metaprogramación, fábricas innecesarias, inyección compleja,
capas genéricas no utilizadas, estadísticas y presentación de resultados
dentro de la librería.

La separación entre robot, controlador y simulación se considera valiosa y
educativa. Debe conservarse salvo que aparezca una necesidad concreta que la
invalide.

## Arquitectura actual

La arquitectura tiene tres responsabilidades principales:

```text
Simulación síncrona          Robot                         Controlador
------------------          -----                         -----------
decide cuándo avanzar       expone sensores y pose       declara capacidades
step()                      recibe órdenes de movimiento lee el robot
                                                        devuelve (avance, giro)
```

El ciclo de Webots recomendado es:

```python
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

### Robots

`IRobotBase` define el contrato común y no depende de Webots:

- `get_pose()`;
- `set_drive_command(forward_speed, steering_speed)`;
- `stop()`;
- `get_capabilities()`;
- `require_capabilities()`;
- `is_ready()`.

`IDifferentialRobot` añade la geometría del robot diferencial y convierte el
comando de avance y giro en velocidades de las ruedas mediante
`set_differential_motor_velocities()`.

La jerarquía Webots es:

```text
IRobotBase
└── IDifferentialRobot
    └── WebotsDifferentialRobotWithLidarGpsCompass
        ├── EPuck
        └── RosBot
```

El diagrama completo y su explicación deben mantenerse actualizados en:

```text
docs/tutorials/jerarquia robots/tutorial_jerarquia_robots.md
docs/tutorials/jerarquia robots/robot_hierarchy.svg
docs/tutorials/jerarquia robots/robot_hierarchy.png
```

El diagrama de jerarquía se considera un recurso pedagógico esencial y no debe
omitirse en futuras revisiones.

### Simulación síncrona

`step()` ya no pertenece al robot. Pertenece a `ISynchronousSimulation`, pues
lo que avanza es el mundo simulado completo, no un robot particular.

`WebotsSimulation` implementa esta interfaz y posee la única instancia de
`controller.Robot` de Webots y el `time_step`. `EPuck` y `RosBot` reciben esa
simulación para acceder a la misma instancia y, a través de ella, a sus
dispositivos. Los robots no pueden hacer avanzar el reloj.

Pasar `simulation` al constructor del robot es una decisión pragmática motivada
por la API de Webots, que reúne en `controller.Robot` tanto `step()` como
`getDevice()`. Una mejora futura posible sería ocultar mejor el atributo
interno de Webots mediante un método como `get_device(name)`, pero no se añadió
otra clase de contexto porque complicaría innecesariamente la arquitectura
docente.

Una futura integración con CoppeliaSim debería crear una clase como
`CoppeliaSimulation` que implemente `ISynchronousSimulation`. No se debe volver
a introducir `step()` en los robots para hacerlo.

### Preparación para ROS 2

ROS 2 no es una simulación síncrona y no debe implementar
`ISynchronousSimulation`. La jerarquía está preparada conceptualmente para un
adaptador dirigido por eventos:

- los callbacks de sensores almacenarán la última lectura recibida;
- `is_ready()` indicará si ya llegó al menos una lectura válida de cada
  capacidad necesaria;
- un temporizador invocará `controller.update(robot)`;
- `set_drive_command()` publicará el mensaje de velocidad;
- los controladores existentes no deberán cambiar.

No se añadieron aún `rclpy`, mensajes, topics ni clases ROS. Se acordó posponer
esa implementación hasta que se utilice realmente, manteniendo ahora solo el
contrato que permitirá incorporarla sin cambiar la estructura general.

## Capacidades

Los controladores dependen de capacidades funcionales, no de sensores físicos
concretos. Las capacidades actuales están declaradas en
`src/robot_simur_uo/capabilities.py`:

```text
differential_drive
pose_2d
range_scan
proximity_distances
rgb_image
depth_image
imu_measurements
wheel_odometry
```

Por ejemplo, `pose_2d` puede proceder de GPS y brújula en Webots, de odometría
o de un sistema externo de localización en ROS. De forma análoga,
`range_scan` representa la información que necesita el algoritmo y no obliga a
que el sensor sea una clase concreta de LiDAR.

Cada controlador debe publicar `required_capabilities`, comprobarlas con
`check_compatibility(robot)` y leer únicamente la API común asociada a ellas.
Si faltan capacidades, el mensaje debe identificar claramente el controlador,
el robot y lo que falta.

Se descartó codificar sensores en los nombres de los controladores mediante
siglas como `LGC`. Los nombres deben describir el algoritmo y, cuando sea
relevante, la capacidad empleada con palabras legibles. Ejemplos actuales:

- `NavigationController`;
- `ReactiveNavigationRangeScanController`;
- `PotentialFieldRangeScanController`.

## Controladores simplificados

Todos los controladores siguen el mismo contrato:

```python
drive_speed, steering_speed = controller.update(robot)
```

`update()` lee el estado y devuelve una orden, pero nunca llama a `step()` ni
aplica directamente el comando al robot.

Se conservaron y simplificaron:

- `NavigationController`: control proporcional hacia un objetivo;
- `NavigationLookAhead`: punto de anticipación, conservado porque es un
  concepto central del curso;
- `RandomNavigationController`: selección sencilla de objetivos aleatorios;
- `WaypointNavigationController`: lista explícita de puntos y uso de
  `NavigationLookAhead`;
- `PotentialFieldRangeScanController`: suma directa de atracción y repulsión,
  sin estadísticas ni presentación;
- `ReactiveNavigationRangeScanController`: navegación reactiva sencilla que
  separa claramente la obtención de la distancia frontal y la decisión de
  avanzar o girar.

El antiguo controlador denominado como Bug0 no implementaba realmente Bug0.
Se renombró como navegación reactiva basada en `range_scan` para no enseñar un
nombre algorítmico incorrecto.

## Robots y sensores

`EPuck` y `RosBot` mantienen métodos directos y explícitos para los sensores,
porque son más fáciles de descubrir y explicar en una primera práctica.

La clase base Webots proporciona pose mediante GPS y brújula y un barrido común
mediante `get_range_scan()`. El formato común del barrido es una secuencia de
pares `(distancia_en_metros, angulo_en_radianes)`.

Además:

- `EPuck` expone sensores de distancia, cámara RGB y motores diferenciales;
- `RosBot` expone sensores de distancia, encoders, acelerómetro, giróscopo,
  brújula de la IMU, cámara RGB, cámara de profundidad y cuatro motores.

Se acordó que una segunda fase podrá simplificar más los adaptadores de robots
y sensores, pero sin ocultar lo esencial tras abstracciones avanzadas.

## Demos y documentación

Las demos se redujeron para mostrar el bucle fundamental y eliminar estadísticas,
formatos de presentación y artificios de Python. Los principales grupos son:

```text
webots_demos/_skeleton_demo
webots_demos/basic_demo
webots_demos/sensor_test_demo
webots_demos/navigation_demo
webots_demos/random_navigation_demo
webots_demos/waypoint_navigation_demo
webots_demos/reactive_navigation_demo
webots_demos/potential_field_navigation_demo
webots_demos/random_navigation_mapping
```

Se corrigieron rutas `EXTERNPROTO`, correspondencias entre mundos y
controladores, lanzadores de demos y metadatos de instalación. Los archivos de
entrada de Webots crean primero `WebotsSimulation`, después el robot y ejecutan
el bucle sobre `simulation.step()`.

Documentos principales para retomar el trabajo:

- `README.rst`: presentación general e instalación;
- `docs/arquitectura.md`: explicación vigente de la arquitectura;
- `docs/tutorials/jerarquia robots/tutorial_jerarquia_robots.md`: tutorial de
  clases, capacidades y jerarquía;
- `STABILIZATION.md`: criterios y alcance de la estabilización conservadora;
- `MANUAL_VERIFICATION.md`: comprobaciones realizadas y lista de ejecución
  manual pendiente.

Durante el trabajo también se prepararon materiales Marp del curso en la
carpeta externa `Materiales Curso 25-26`. Se acordó que cada presentación en
Markdown debe incluir un `README.md` y un script `generar_presentacion.sh` capaz
de generar HTML y PDF con un único comando, sin obligar a conservar esos
artefactos generados. Esos materiales no forman parte del núcleo de este
repositorio y deben revisarse en su propia ubicación.

## Verificación realizada

Antes de promover la estabilización a `main` se comprobó:

- compilación de los módulos de `src/` y de los controladores de las demos;
- estilo de las zonas modificadas;
- correspondencia entre mundos y controladores;
- inicialización simulada de `EPuck` y `RosBot`;
- sensores, motores, parada, saturación y disponibilidad tras el primer paso;
- ausencia de `step()` en los robots;
- ciclo completo de una demo mínima mediante `simulation.step()`;
- generación de la documentación Sphinx y de la referencia de API.

La última comprobación ligera de compilación y formato se repitió justo antes
de publicar `main`.

No obstante, tras el último cambio arquitectónico sigue siendo necesario abrir
y observar de nuevo los mundos en Webots antes de entregarlos al alumnado. La
lista exacta se encuentra en `MANUAL_VERIFICATION.md`. No deben marcarse como
realizadas comprobaciones visuales que no se hayan observado realmente.

## Criterios para cambios futuros

Antes de añadir una clase o abstracción, responder:

1. ¿aparece en una práctica concreta del curso?;
2. ¿aclara un concepto o solo oculta código sencillo?;
3. ¿puede explicarse a un estudiante principiante sin introducir varios
   patrones adicionales?;
4. ¿conserva los controladores independientes de Webots, CoppeliaSim y ROS?;
5. ¿mantiene `step()` fuera del robot?

Reglas acordadas:

- preferir cambios pequeños y comprobables;
- mantener métodos explícitos para los sensores importantes;
- separar adquisición de datos, decisión y aplicación del comando;
- no añadir estadísticas ni representación gráfica al núcleo;
- no introducir una jerarquía genérica de runtimes mientras no sea necesaria;
- actualizar siempre la documentación y el diagrama de jerarquía cuando cambie
  la arquitectura;
- probar tanto `EPuck` como `RosBot` cuando se modifique su clase base;
- comprobar capacidades al arrancar una demo que use un controlador;
- evitar nombres con cadenas de siglas difíciles de leer;
- conservar el código fuente como ejemplo de Python sencillo.

## Siguiente punto de trabajo recomendado

El siguiente paso más seguro es ejecutar en Webots la lista pendiente de
`MANUAL_VERIFICATION.md`, empezando por:

1. demo mínima de `EPuck`;
2. demo mínima de `RosBot`;
3. demo completa de sensores del `RosBot`;
4. demo de sensores del `EPuck`;
5. navegación, waypoints, navegación reactiva y campos potenciales.

Después conviene revisar el tutorial inicial que utilizará el alumnado y
asegurarse de que parte de un mundo con `RosBot`, crea desde cero los archivos
del controlador, explica cuál se selecciona en la propiedad `controller` de
Webots e incluye tanto lectura de todos los sensores como manejo básico de los
motores. El tutorial debe ser directo, lineal y válido para programadores no
expertos.
