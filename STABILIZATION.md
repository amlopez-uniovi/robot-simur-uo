# Estabilización docente de `robot-simur-uo`

## Objetivo

Preparar una versión fiable para la asignatura manteniendo la API original y
su forma directa de programar:

```python
robot = RosBot()

while robot.step() != -1:
    robot.move_forward()
    print(robot.get_gps_position())
```

La prioridad es que el alumnado pueda mover un robot, leer sus sensores y
modificar las demos antes de estudiar patrones arquitectónicos.

## Qué no se hará en esta rama

- No se introducirá un nuevo `Runtime`.
- No se sustituirán los métodos de sensores por un registro de capacidades.
- No se exigirán observaciones tipadas, proveedores de pose ni árboles de
  transformaciones.
- No se reorganizará todo el paquete en una única modificación.
- No se eliminará una API pública sin disponer de una transición sencilla.

La propuesta que explora esas ideas se conserva por separado en
`refactor/mobile-robot-abstraction` y está marcada como experimental.

## Reglas de estabilización

1. Mantener ejemplos de iniciación en un único archivo siempre que sea
   posible.
2. Corregir primero fallos reproducibles; refactorizar solo el código necesario
   para corregirlos.
3. Añadir una prueba por cada comportamiento corregido.
4. Separar las pruebas automáticas de las comprobaciones manuales en Webots.
5. Probar e-puck y RosBot cuando una modificación afecte a la clase base.
6. Documentar con claridad qué se ha probado y qué queda pendiente.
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
- verificar las dependencias de pruebas;
- ejecutar las pruebas en las versiones de Python admitidas;
- evitar que archivos generados o de estado local entren en Git.

### 2. Núcleo matemático

- probar conversiones de coordenadas y poses;
- probar la conversión de velocidad lineal y angular a velocidades de rueda;
- probar saturaciones y casos límite;
- probar mapas y waypoints sin arrancar Webots.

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

- las pruebas automáticas pasen en un entorno limpio;
- todas las demos incluidas tengan una comprobación manual registrada;
- el tutorial inicial pueda completarse siguiendo únicamente sus
  instrucciones;
- los errores conocidos estén corregidos o explícitamente documentados;
- no queden advertencias de “estabilización en curso” en los materiales para
  estudiantes.
