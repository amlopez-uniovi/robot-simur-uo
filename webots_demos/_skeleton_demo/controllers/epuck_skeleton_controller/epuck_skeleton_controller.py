"""Punto de entrada de Webots para la demo mínima con e-puck."""

from robot_simur_uo.webots.epuck_robot import EPuck
import sys
import os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from skeleton_controller import run_skeleton_demo

if __name__ == "__main__":
    run_skeleton_demo(EPuck)
