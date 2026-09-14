# Guía para estudiantes de **robot-simur-uo**

> Documento introductorio para comprender, instalar y usar la librería en asignaturas/prácticas. Mantén esta guía junto al código fuente.

---

## 1) ¿Qué es *robot-simur-uo*?

**robot-simur-uo** es una librería Python para **simulación y control de robots** en el contexto docente de la Universidad de Oviedo. Proporciona:

- **Controladores** de navegación (reactiva, look-ahead, campos potenciales, aleatoria y por waypoints).
- **Interfaces** de robot y de simulación síncrona.
- **Adaptadores Webots** (simulación, e-puck y RosBot).
- **Utilidades**: coordenadas, LiDAR y mapas de ocupación.

Objetivo: que el alumnado pueda **experimentar rápido** con robots simulados y luego **profundizar** en el código.

---

## 2) Requisitos e instalación

### Requisitos
- Python ≥ 3.8 (probado con 3.10+).
- `pip` actualizado.
- **Opcional:** `venv`/`conda` para aislar dependencias.
- **Para demos:** [Webots](https://cyberbotics.com/) instalado (las demos viven en `webots_demos/`).
- **Para doc:** `sphinx`, `myst-parser` (si usas Markdown), y un tema (`furo` o similar).

> El proyecto usa **PyScaffold** y `setuptools_scm` para versionado. Las dependencias mínimas vienen declaradas en `setup.cfg` (no hay librerías pesadas por defecto).

### Instalación (editable)
```bash
# 1) Clona el repositorio
git clone https://github.com/amlopez-uniovi/robot-simur-uo.git
cd robot-simur-uo

# 2) (Opcional) Crea y activa entorno
python -m venv .venv
# Windows: .venv\Scripts\activate
# Linux/Mac:
source .venv/bin/activate

# 3) Instala en modo editable
pip install -U pip setuptools setuptools_scm wheel
pip install -e .
```

---

## 3) Comprueba el robot antes de usar un controlador

Los sensores físicos y las capacidades funcionales se muestran por separado:

```python
from robot_simur_uo.webots import RosBot, WebotsSimulation

simulation = WebotsSimulation()
robot = RosBot(simulation)

print(robot.get_sensor_types())
print(robot.get_capabilities())
```

Cada controlador declara la información y actuación que necesita:

```python
from robot_simur_uo.controllers import ReactiveNavigationRangeScanController

controller = ReactiveNavigationRangeScanController()
print(controller.required_capabilities)
```

La comprobación debe hacerse una vez, antes del bucle de Webots:

```python
controller.check_compatibility(robot)

while simulation.step():
    if not robot.is_ready(controller.required_capabilities):
        continue

    drive_speed, steering_speed = controller.update(robot)
    robot.set_drive_command(drive_speed, steering_speed)
```

Consulta el tutorial de jerarquía para ver el diagrama completo y la relación
entre simulaciones, robots, sensores y controladores. La guía de arquitectura
explica por qué `step()` pertenece a una simulación síncrona, cómo podrá
incorporarse CoppeliaSim y cómo se reutilizará el mismo controlador en ROS 2.
