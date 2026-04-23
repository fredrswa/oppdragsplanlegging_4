
import subprocess
import re
from pathlib import Path


import src.config as con

domain_file  = con.PDDL_domain_plc
problem_file = con.PDDL_problem_plc
plan_file    = con.PDDL_plan_plc
def generate_plan():
    if con.use_precalled_stp == False:
        cmd = [
            "python2.7",
            "bin/plan.py",
            "stp-2",
            domain_file,
            problem_file,
            ]
        subprocess.run(cmd, cwd=con.PDDL_cwd)
        

    file    = Path(con.PDDL_cwd) / plan_file
    content = file.read_text()

    #x.xxx: (action turtlebot0 waypoint1 waypoint2 route) [end_time]
    
    plan = []

    content = content.split("\n")
    for line in range(0,len(content)-1):
        task = content[line].split(" ")
        plan.append({
                    "start":float(task[0][0:-1]),
                    "action":task[2],
                    "robot":task[3],
                    "wp1":task[4],
                    "wp2":task[5],
                    "route":task[6],
                    "end":float(task[8][1:-1])
                })
    #print(plan)
    return plan

 
