# Registro de comprobación manual

Este documento registra comprobaciones observables de la rama
`stabilization/course-25-26`. No sustituye la ejecución de los mundos en
Webots.

## Comprobaciones estáticas realizadas

Fecha: 13 de septiembre de 2026.

| Comprobación | Resultado |
|---|---|
| Compilación de los módulos Python de `src/` | Correcta |
| Compilación de los controladores Python | Correcta |
| Correspondencia entre cada mundo y su controlador | Correcta tras reparar `RosBot skeleton world.wbt` |
| Búsqueda de rutas `EXTERNPROTO` absolutas | Correcta tras sustituir tres rutas locales |
| Correspondencia entre función importada y función ejecutada | Correcta tras reparar dos lanzadores de mapeado |
| Dependencias utilizadas frente a metadatos de instalación | `numpy` y `matplotlib` declaradas en el paquete y en la documentación |
| Importación de `robot_simur_uo`, `EPuck` y `RosBot` | Correcta con el código fuente local |
| Referencias Python a nombres no definidos | Ninguna detectada |
| Métodos duplicados en los controladores | Eliminada la duplicación de `calculate_control_commands()` |

## Limitación del equipo actual

El ejecutable de Webots instalado en este equipo aborta antes de abrir un
mundo con este mensaje:

```text
Incompatible processor. This Qt build requires the following features: neon
```

El equipo es `arm64` y la aplicación contiene binarios `arm64` y `x86_64`, por
lo que debe revisarse o reinstalarse Webots antes de completar la validación
visual. Esta incidencia afecta al entorno instalado, no demuestra un fallo de
la librería.

## Comprobación manual prioritaria en Webots

### Demo mínima con e-puck

Mundo:

```text
webots_demos/_skeleton_demo/worlds/epuck skeleton world.wbt
```

- [ ] El mundo abre sin errores de `EXTERNPROTO`.
- [ ] Webots encuentra `epuck_skeleton_controller`.
- [ ] El robot avanza en línea recta a baja velocidad.
- [ ] Al detener el controlador, los motores quedan parados.
- [ ] La consola no muestra excepciones.

### Demo mínima con RosBot

Mundo:

```text
webots_demos/_skeleton_demo/worlds/RosBot skeleton world.wbt
```

- [ ] Webots encuentra `rosbot_skeleton_controller`.
- [ ] El robot avanza en línea recta a baja velocidad.
- [ ] Las cuatro ruedas giran en el sentido esperado.
- [ ] Al detener el controlador, los motores quedan parados.
- [ ] La consola no muestra excepciones.

### Sensores del RosBot

Mundo:

```text
webots_demos/sensor_test_demo/worlds/RosBot sensor test world.wbt
```

- [ ] Se inicializan GPS, brújula y LiDAR.
- [ ] Se inicializan acelerómetro, giróscopo y brújula de la IMU.
- [ ] Se leen los cuatro sensores de distancia.
- [ ] Se leen los cuatro encoders.
- [ ] Se obtiene una imagen RGB.
- [ ] Se obtiene una imagen de profundidad.
- [ ] El robot gira y se detiene al completar la demo.
- [ ] `robot.log_devices()` no informa de atributos inexistentes.

## Procedimiento común

Para cada mundo:

1. abrir el mundo en Webots;
2. pulsar **Reset**;
3. pulsar **Run**;
4. observar el movimiento y la consola;
5. detener y volver a ejecutar;
6. marcar únicamente las comprobaciones realmente observadas;
7. anotar cualquier error con el nombre del mundo y el mensaje completo.
