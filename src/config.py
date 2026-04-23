username = "nua"


PDDL_cwd            = f"/home/{username}/catkin_ws/src/temporal-planning-main/temporal-planning/"
PDDL_domain_plc     = "domains/ttk4192/domain/PDDL_domain_1.pddl"
PDDL_problem_plc    = "domains/ttk4192/problem/PDDL_problem_1.pddl"
PDDL_plan_plc       = "tmp_sas_plan.1" 

use_precalled_stp = True

# Tunable PID Values
P_steering = 1.3
I_steering = 0
D_steering = 0.40

P_moving = 1.2
I_moving = 0.01
D_moving = 0.08

# Car length
car_l = 0.01
from math import pi
waypoint_table = {
        "waypoint0": [0.30, 0.30, 0.00],
        "waypoint1": [1.70, 0.60, pi/2],
        "waypoint2": [3.40, 1.00, pi*3/2],
        "waypoint3": [3.30, 2.55, pi/2],
        "waypoint4": [5.00, 0.40, pi],
        "waypoint5": [0.90, 2.50, pi],
        "waypoint6": [3.80, 1.10, pi/2],
        }
obs = [     #walls
            [0.00, 0.00, 5.21, 0.01],
            [0.00, 0.00, 0.01, 2.75],
            [0.00, 2.75, 5.21, 0.01],
            [5.21, 0.00, 0.01, 2.75],
            # side boxes
            [0.00, 1.00, 0.50, 0.20],
            [3.30, 0.00, 1.91, 0.20],
            # boxes
            #[1.60, 0.80, 0.50, 0.20],
            #[3.20, 0.80, 0.50, 0.20],
            #[3.50, 1.55, 0.40, 0.20],
            #[2.40, 1.45, 0.40, 0.40],
            #[1.20, 1.45, 0.20, 0.40]

        ]



