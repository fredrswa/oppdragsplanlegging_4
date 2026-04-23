# This code implements an STRIPS planning 
# Uses some functions from Github
# date: 21.09.2022

#!/usr/bin/env python3
from os import system, name
from time import time
import time
import re
import argparse
import random
from misc.profiling import run_profile, str_profile
from misc.functions import randomize, elapsed_time
from misc.utils import SEPARATOR
from strips.utils import default_plan, SEARCHES, EVALUATORS, HEURISTICS, SUCCESSORS
import strips.domains.turtlebot3_world as domains

""" STRIPS PLANNER --------------------------------------------------------------------------

"""
def solve_strips(problem, print_profile=False, **kwargs):
    initial, goal, operators = problem()
    operators = randomize(operators)

    #dt = datetime.datetime.now()
    #directory = DIRECTORY + '{}/{}/{}/'.format(problem.__name__,
    # dt.strftime('%Y-%m-%d'), dt.strftime('%H-%M-%S'))
    print('Solving strips problem ' + problem.__name__ + '\n' + SEPARATOR)

    def execute():
        start_time = time.time()
        try:
            output = default_plan(initial, goal, operators, debug=None, **kwargs) # None | simple_debug
        except KeyboardInterrupt:
            output = None, elapsed_time(start_time)
        #make_dir(directory)
        #print('Created directory:', directory)
        return output

    (plan, state_space), profile_output = run_profile(execute)
    print("Plan type : ",type(plan))
    
    #print('Wrote', directory+'profile')
    print(SEPARATOR)

    data = (str(plan) if (plan is not None) else 'Unable to find a plan') + '\n\n' + str(state_space)
    print(data)

    #write(directory + 'planner_statistics', data)
    #print('Wrote', directory+'planner_statistics')

    if print_profile:
        print(SEPARATOR)
        print(str_profile(profile_output))
    print(SEPARATOR)
    # geeting the plan from the raw message of plan
    data=data[:-100]
    print(data)
    plan_strip=[]
    pattern = " \|(.*?){"
    for record in data.split("}"):
       substring = re.search(pattern, data).group(1)
       data=data.replace(substring+"{","")
       plan_strip.append(substring)
    print("Plan STRIPS",plan_strip)
    print("")


# define our clear function
def clear():
  
    # for windows
    if name == 'nt':
        _ = system('cls')
  
    # for mac and linux(here, os.name is 'posix')
    else:
        _ = system('clear')

if __name__ == '__main__':

        clear()  # We define a function to clear the console Aea!
        print("---Executing STRIP planner")
        #time.sleep(1)
        global DIRECTORY
        DIRECTORY="./simulations/strips/planning/"

        parser = argparse.ArgumentParser()
        parser.add_argument('-p', '--problem', default='turtlebot3')
        parser.add_argument('-q', '--profile', action='store_true')
        parser.add_argument('-s', '--search', type=str,
                    default='eager', choices=sorted(SEARCHES), help='')
        parser.add_argument('-e', '--evaluator', type=str,
                    default='greedy', choices=sorted(EVALUATORS), help='')
        parser.add_argument('-heu', '--heuristic', type=str,
                    default='ff', choices=sorted(HEURISTICS), help='')
        parser.add_argument('-suc', '--successors', type=str,
                    default='all', choices=sorted(SUCCESSORS), help='')
        parser.add_argument('-seed', '--seed', default=None, help='')
        args = parser.parse_args()
        print(args)

        random.seed(args.seed)
        print('Random seed:', args.seed)
        print('Random value:', random.random())

        if hasattr(domains, args.problem):
            problem = getattr(domains, args.problem)
        else:
            print(args.problem, 'is not a valid problem')

        solve_strips(problem, args.profile, search=args.search, evaluator=args.evaluator,
                heuristic=args.heuristic, successors=args.successors)


        print("The STRIP plan was computed successfully")


