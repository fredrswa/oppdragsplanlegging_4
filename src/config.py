#username = "nua"
username = "ttk4192"


PDDL_cwd            = f"/home/{username}/catkin_ws/src/temporal-planning-main/temporal-planning/"
PDDL_domain_plc     = "domains/ttk4192/domain/PDDL_domain_1.pddl"
PDDL_problem_plc    = "domains/ttk4192/problem/PDDL_problem_1.pddl"
PDDL_plan_plc       = "tmp_sas_plan.1" 

use_precalled_stp = True

# Tunable PID Values
P_steering = 2.5
I_steering = 0.00
D_steering = 0.0

P_moving = 2
I_moving = 0.01
D_moving = 0.08

# Car length
car_l = 0.1
from math import pi
waypoint_table = {
        "waypoint0": [0.40, 0.40, 0.00],
        "waypoint1": [1.47, 0.2, pi/2],
        "waypoint2": [3.11, 1.1, pi*3/2],
        "waypoint3": [3.45, 2.4, pi/2],
        "waypoint4": [4.80, 0.50, pi],
        "waypoint5": [0.90, 2.45, pi],
        "waypoint6": [3.80, 1.30, pi/2],
        }
obs = [     #walls hh
            [0.00, 0.00, 5.17, 0.001],
            [0.00, 0.00, 0.001, 2.82],
            [0.00, 2.82, 5.17, 0.001],
            [5.17, 0.00, 0.001, 2.82],
            # side boxes
            [0.00, 0.98, 0.505, 0.204],
            [3.30, 0.00, 1.86, 0.20],
            # boxes
            #[1.47, 0.49, 0.30, 0.17], #1
            [3.11, 0.67, 0.39, 0.17], #2
            [1.01, 1.74, 0.34, 0.31], #3
            [2.30, 1.72, 0.42, 0.33], #4
            [3.62, 1.76, 0.39, 0.17] #5

        ]


