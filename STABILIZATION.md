# Estabilización docente de `robot-simur-uo`

## Objetivo

Preparar una versión fiable para la asignatura con una API pequeña y una forma
directa de programar:

```python
from robot_simur_uo.webots import RosBot, WebotsSimulation

simulation = WebotsSimulation()
robot = RosBot(simulation)

while simulation.step():
    robot.move_forward()
    print(robot.get_gps_position())
```

La prioridad es que el alumnado pueda mover un robot, leer sus sensores y
modificar las demos antes de estudiar patrones arquitectónicos.

## Qué no se hará en esta rama

- No se introducirá una jerarquía general de `Runtime`. Solo se define el
  contrato mínimo `ISynchronousSimulation` para los simuladores que avanzan
  explícitamente mediante `step()`.
- No se sustituirán los métodos directos de sensores por una arquitectura de
  proveedores. Se mantiene únicamente un catálogo declarativo y sencillo para
  comprobar la compatibilidad de los controladores.
- No se exigirán observaciones tipadas, proveedores de pose ni árboles de
  transformaciones.
- No se añadirán capas o abstracciones que no se utilicen en las prácticas.

La propuesta experimental que exploraba esas ideas se descartó. Esta rama no
depende de ella ni pretende recuperarla durante la estabilización docente.

## Reglas de estabilización

1. Mantener ejemplos de iniciación en un único archivo siempre que sea
   posible.
2. Corregir primero fallos reproducibles; refactorizar solo el código necesario
   para corregirlos.
3. No añadir nuevas pruebas automáticas durante esta primera fase.
4. Registrar las comprobaciones manuales realizadas en Webots.
5. Comprobar e-puck y RosBot cuando una modificación afecte a la clase base.
6. Documentar con claridad qué se ha comprobado y qué queda pendiente.
7. Evitar dependencias nuevas salvo que sean imprescindibles.

## Punto de partida

- Rama de origen: `main`.
- Commit de origen: `8c49167`.
- Pruebas existentes: 2.
- Resultado inicial: 2 pruebas superadas.
- Cobertura inicial: no representativa; las pruebas existentes solo comprueban
  el esqueleto generado del paquete.
- Verificación manual de todas las demos de Webots: pendiente.
- Verificación con un robot físico: fuera del alcance inicial.

## Trabajo previsto

### 1. Entorno reproducible

- comprobar la instalación editable;
- comprobar que los módulos y controladores se pueden cargar;
- evitar que archivos generados o de estado local entren en Git.

### 2. Núcleo matemático

- comprobar manualmente conversiones de coordenadas y poses;
- comprobar la conversión de velocidad lineal y angular a velocidades de rueda;
- revisar saturaciones y casos límite;
- revisar los mapas y representar los waypoints mediante listas sencillas.

### 3. Robots y sensores

- probar la inicialización de e-puck y RosBot con dispositivos simulados;
- comprobar nombres de motores y sensores;
- comprobar avance, giro, parada y limpieza;
- comprobar GNSS, brújula, LiDAR, IMU, encoders y cámaras.

### 4. Demos de Webots

- comprobar que cada mundo referencia un controlador existente;
- ejecutar manualmente cada combinación de mundo y robot;
- registrar el resultado de cada demo;
- simplificar primero la demo de iniciación.

### 5. Documentación y entrega

- crear el tutorial inicial de RosBot con un único controlador;
- documentar la API que realmente utiliza el alumnado;
- preparar una lista de instalación y diagnóstico;
- ejecutar la lista de verificación final en un equipo limpio.

## Condición para entregar la librería

La rama podrá considerarse preparada cuando:

- la instalación y la importación funcionen en un entorno limpio;
- todas las demos incluidas tengan una comprobación manual registrada;
- el tutorial inicial pueda completarse siguiendo únicamente sus
  instrucciones;
- los errores conocidos estén corregidos o explícitamente documentados;
- no queden advertencias de “estabilización en curso” en los materiales para
  estudiantes.
