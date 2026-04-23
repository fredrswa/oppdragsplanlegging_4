#!/usr/bin/env python3
import rospy
import os
import tf
import numpy as np
import matplotlib.pyplot as plt
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from math import pi, sqrt, atan2, tan
from os import system, name
import time
import re
import fileinput
import sys
import argparse
import random
import matplotlib.animation as animation
from datetime import datetime
from matplotlib.collections import PatchCollection, LineCollection
from matplotlib.patches import Rectangle
from itertools import product
from utils.astar import Astar
from utils.utils import plot_a_car, get_discretized_thetas, round_theta, same_point
import cv2
from std_msgs.msg import String
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
import shutil
import copy
# Import here the packages used in your codes

from utils.grid import Grid
from utils.car import SimpleCar
from utils.environment import Environment
from utils.dubins_path import DubinsPath

import src.config as con
import src.STP as STP
import src.turtleBot3_actions as actions


waypoint_table = {
        "waypoint0": [0.30, 0.30, 0.00],
        "waypoint1": [1.70, 0.70, pi/2],
        "waypoint2": [1.80, 0.90, pi*3/2],
        "waypoint3": [1.90, 2.75, pi/2],
        "waypoint4": [5.21, 0.20, pi],
        "waypoint5": [0.90, 0.20, pi],
        "waypoint6": [1.40, 1.00, pi/2],
        }


def main():
    print(f"Running on user: {con.username}\n Remember to change this in src/config.py if this is wrong")
    print("Generating STP file \"smp_sas_plan.1\"" )
    plan = STP.generate_plan()    
    #plan = []
    # Start simulations with battery = 100%
    battery = 100

    task_id = 0
    tasks   = len(plan)
    while task_id < tasks:
        if plan[task_id]["action"] == "check_pump_picture_ir":
            print("Inspect -pump")
            time.sleep(1)

        if plan[task_id]["action"]=="check_seals_valve_picture_eo":
            print("check-valve-EO")
            time.sleep(1)

        if plan[task_id]["action"]=="move_robot":
            print("move_robot_waypoints")
            print(plan[task_id]["wp1"])
            print(plan[task_id]["wp2"])
            wp1 = plan[task_id]["wp1"]
            wp2 = plan[task_id]["wp2"]
            wp1 = waypoint_table[wp1]
            wp2 = waypoint_table[wp2]
            actions.move_robot_waypoint0_waypoint1(wp1, wp2)
            time.sleep(1)

        if plan[task_id]["action"]=="move_charge_robot":
            print("Going to rechard robot")
            time.sleep(1)

        if plan[task_id]["action"]=="charge_battery":
            print("charging battery")
            time.sleep(1)

        task_id += 1

    print("--------------------------------------")
    print("All tasks were performed successfully")
    time.sleep(10)  

def test_robot():
    print("Running test functions: Remember to comment this out")

   #actions.move_robot_waypoint0_waypoint1()
   #actions.move_robot_waypoint0_waypoint1(2, 3)
   #actions.move_robot_waypoint0_waypoint1(3, 4)

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        rospy.loginfo("Action terminated")
