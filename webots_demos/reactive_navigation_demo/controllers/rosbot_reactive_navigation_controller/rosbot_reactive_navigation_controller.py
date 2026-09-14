import os
import sys

from robot_simur_uo.webots import RosBot

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from reactive_navigation_demo_controller import run_reactive_navigation_demo


if __name__ == "__main__":
    run_reactive_navigation_demo(RosBot)
