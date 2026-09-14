# Registro de comprobación manual

Este documento registra comprobaciones observables de la rama
`stabilization/course-25-26`. No sustituye la ejecución de los mundos en
Webots.

## Comprobaciones estáticas realizadas

Fecha: 13–14 de septiembre de 2026.

| Comprobación | Resultado |
|---|---|
| Compilación de los módulos Python de `src/` | Correcta, repetida el 14 de septiembre tras introducir capacidades |
| Compilación de los controladores Python | Correcta |
| Correspondencia entre cada mundo y su controlador | Correcta tras reparar `RosBot skeleton world.wbt` |
| Búsqueda de rutas `EXTERNPROTO` absolutas | Correcta tras sustituir tres rutas locales |
| Correspondencia entre función importada y función ejecutada | Correcta tras reparar dos lanzadores de mapeado |
| Dependencias utilizadas frente a metadatos de instalación | `numpy` y `matplotlib` declaradas en el paquete y en la documentación |
| Importación de `robot_simur_uo`, `EPuck` y `RosBot` | Correcta con el código fuente local |
| Referencias Python a nombres no definidos | Ninguna detectada |
| Métodos duplicados en los controladores | Eliminada la duplicación de `calculate_control_commands()` |
| Importación de las clases renombradas | Correcta |
| Contratos de los controladores | `NavigationController` exige pose y tracción; Bug0 y campos potenciales añaden barrido de distancias |
| Error ante capacidades ausentes | Correcto y legible: identifica controlador, robot y capacidades que faltan |

## Entorno utilizado

Se ha utilizado Webots R2025a en un Mac `arm64`. El arranque nativo falla por
una incompatibilidad de Qt:

```text
Incompatible processor. This Qt build requires the following features: neon
```

La versión `x86_64` funciona mediante Rosetta y ha permitido ejecutar los
mundos en modo rápido y sin renderizado. Para la ejecución se indicó
temporalmente `/opt/anaconda3/bin/python` como intérprete de Webots. La
preferencia original quedó restaurada al finalizar.

La ejecución sin renderizado permite comprobar controladores, dispositivos y
mensajes, pero no sustituye una inspección visual del movimiento.

## Comprobación manual prioritaria en Webots

### Demo mínima con e-puck

Mundo:

```text
webots_demos/_skeleton_demo/worlds/epuck skeleton world.wbt
```

- [x] El mundo abre sin errores de `EXTERNPROTO`.
- [x] Webots encuentra `epuck_skeleton_controller`.
- [ ] El robot avanza en línea recta a baja velocidad.
- [ ] Al detener el controlador, los motores quedan parados.
- [x] La consola no muestra excepciones durante la ejecución observada.

### Demo mínima con RosBot

Mundo:

```text
webots_demos/_skeleton_demo/worlds/RosBot skeleton world.wbt
```

- [x] Webots encuentra `rosbot_skeleton_controller`.
- [ ] El robot avanza en línea recta a baja velocidad.
- [ ] Las cuatro ruedas giran en el sentido esperado.
- [ ] Al detener el controlador, los motores quedan parados.
- [x] La consola no muestra excepciones durante la ejecución observada.

### Sensores del RosBot

Mundo:

```text
webots_demos/sensor_test_demo/worlds/RosBot sensor test world.wbt
```

- [x] Se inicializan GPS, brújula y LiDAR.
- [x] Se inicializan acelerómetro, giróscopo y brújula de la IMU.
- [x] Se leen los cuatro sensores de distancia.
- [x] Se leen los cuatro encoders.
- [x] Se obtiene una imagen RGB de 640 × 480.
- [x] Se obtiene una imagen de profundidad de 640 × 480.
- [x] Los motores izquierdos y derechos reciben velocidades opuestas durante el giro.
- [x] El robot completa un giro de 362,2° y el controlador finaliza correctamente.
- [x] `robot.log_devices()` no informa de atributos inexistentes.

### Sensores del e-puck

Mundo:

```text
webots_demos/sensor_test_demo/worlds/epuck sensor test world.wbt
```

- [x] Se inicializan GPS, brújula y LiDAR.
- [x] Se leen los ocho sensores de proximidad.
- [x] Se obtiene una imagen RGB de 52 × 39.
- [x] Los motores reciben velocidades opuestas durante el giro.
- [x] El robot completa un giro de 361,3° y el controlador finaliza correctamente.
- [x] La consola no muestra excepciones.

## Procedimiento común

Para cada mundo:

1. abrir el mundo en Webots;
2. pulsar **Reset**;
3. pulsar **Run**;
4. observar el movimiento y la consola;
5. detener y volver a ejecutar;
6. marcar únicamente las comprobaciones realmente observadas;
7. anotar cualquier error con el nombre del mundo y el mensaje completo.
