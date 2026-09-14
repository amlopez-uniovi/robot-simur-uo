.. image:: https://readthedocs.org/projects/robot-simur-uo/badge/?version=latest
    :alt: ReadTheDocs
    :target: https://robot-simur-uo.readthedocs.io/es/latest/

.. image:: https://img.shields.io/pypi/v/robot-simur-uo.svg
    :alt: PyPI-Server
    :target: https://pypi.org/project/robot-simur-uo/

.. image:: https://img.shields.io/badge/-PyScaffold-005CA0?logo=pyscaffold
    :alt: Project generated with PyScaffold
    :target: https://pyscaffold.org/

|

==============
robot-simur-uo
==============

.. warning::

   **ESTABILIZACIÓN DOCENTE EN CURSO.** Esta rama parte de la API original y
   evita la refactorización experimental. Todavía no debe entregarse al
   alumnado hasta completar la verificación indicada en ``STABILIZATION.md``.

Librería Python para simulación y control de robots en contexto docente

**Documentación:** https://robot-simur-uo.readthedocs.io/es/latest/

Descripción
===========

**robot-simur-uo** es una librería Python para **simulación y control de robots** en el contexto docente de la Universidad de Oviedo. 

Proporciona:

- **Controladores** de navegación (Bug0, lookahead, campos potenciales, random, waypoints)
- **Interfaces de robot** (base y diferencial)
- **Adaptadores Webots** (e-puck, RosBot)
- **Utilidades**: sensores, mapas de ocupación, coordenadas, waypoints, visualización ASCII

Los robots declaran por separado sus sensores físicos y sus capacidades
funcionales. Los controladores indican las capacidades que requieren y
comprueban su compatibilidad con el robot antes de iniciar el bucle de control.

El objetivo es que el alumnado pueda **experimentar rápido** con robots simulados y luego **profundizar** en el código.

Instalación rápida
==================

.. code-block:: bash

    pip install -e .

Para más información, consulta la `documentación completa <https://robot-simur-uo.readthedocs.io/es/latest/>`_.


.. _pyscaffold-notes:

Note
====

This project has been set up using PyScaffold 4.6. For details and usage
information on PyScaffold see https://pyscaffold.org/.
