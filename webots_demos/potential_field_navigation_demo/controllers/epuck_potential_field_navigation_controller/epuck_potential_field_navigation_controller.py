import os
import sys

from robot_simur_uo.webots import EPuck

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from potential_field_navigation_demo_controller import run_potential_field_navigation_demo


if __name__ == "__main__":
    run_potential_field_navigation_demo(EPuck)
