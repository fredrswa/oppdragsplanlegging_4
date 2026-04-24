import rospy
import os
import tf
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from math import pi, sqrt, atan2, tan
#from os import system, name
import time
#import re
#import fileinput
#import sys
import argparse
#import random
from datetime import datetime
#from itertools import product
#from utils.astar import Astar
#from utils.utils import plot_a_car, get_discretized_thetas, round_theta, same_point
import cv2
#from std_msgs.msg import String
#from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
import shutil
import copy
import numpy as np
import matplotlib.pyplot as plt

from utils.grid import Grid
from utils.car import SimpleCar
from utils.environment import Environment
from utils.dubins_path import DubinsPath

from src.PID import PID
import src.config as con

class turtlebot_move():
    """
    Path-following module
    """
    def __init__(self, WAYPOINTS):
        print("Initializing with waypoints = ", WAYPOINTS)
        rospy.init_node('turtlebot_move', anonymous=False)
        rospy.loginfo("Press CTRL + C to terminate")
        rospy.on_shutdown(self.stop)

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.pid_theta = PID(0,0,0)  # initialization

        self.odom_sub = rospy.Subscriber("odom", Odometry, self.odom_callback) # subscribing to the odometer
        self.vel_pub = rospy.Publisher('cmd_vel', Twist, queue_size=10)        # reading vehicle speed
        self.vel = Twist()
        self.rate = rospy.Rate(10)
        self.counter = 0
        self.trajectory = list()

        # track a sequence of waypoints
        for point in WAYPOINTS:
            self.move_to_point(point[0], point[1])
            rospy.sleep(1)
        self.stop()
        rospy.logwarn("Action done.")

        # plot trajectory
        data = np.array(self.trajectory)
        np.savetxt('trajectory.csv', data, fmt='%f', delimiter=',')
        plt.plot(data[:,0],data[:,1])
        plt.show()
    def wrap_to_pi(self, angle):
        return (angle + pi) % (2 * pi) - pi
    def angle_at_wp(self, wp_table: dict, x, y):
        relative_angle = None

        for wp in wp_table.values():
            if wp[0] == x and wp[1] == y:
                relative_angle = wp[2]
                break

        if relative_angle is None:
            rospy.logwarn("Could not find waypoint angle")
            return
    
        current_angle = self.theta
        vel_msg = self.vel

        #We wont use linear components
        vel_msg.linear.x=0
        vel_msg.linear.y=0
        vel_msg.linear.z=0
        vel_msg.angular.x = 0
        vel_msg.angular.y = 0

        speed = 12
        angular_speed = speed*2*pi/360

        angle_error = self.wrap_to_pi(relative_angle - current_angle)
        clockwise = angle_error < 0

        # Checking if our movement is CW or CCW
        if clockwise:
            vel_msg.angular.z = -abs(angular_speed)
        else:
            vel_msg.angular.z = abs(angular_speed)

        rate = rospy.Rate(20)

        while not rospy.is_shutdown():
            current_angle = self.theta
            angle_error = self.wrap_to_pi(relative_angle - current_angle)

            # tolerance in rad
            if abs(angle_error) < 0.05:
                break

            self.vel_pub.publish(vel_msg)
            rate.sleep()

        #Forcing our robot to stop
        vel_msg.angular.z = 0
        self.vel_pub

    def move_to_point(self, x, y):
        # Here must be improved the path-following ---
        # Compute orientation for angular vel and direction vector for linear velocity

        diff_x = x - self.x
        diff_y = y - self.y
        direction_vector = np.array([diff_x, diff_y])
        direction_vector = direction_vector/sqrt(diff_x*diff_x + diff_y*diff_y)  # normalization
        theta = atan2(diff_y, diff_x)

        # We should adopt different parameters for different kinds of movement
        #self.pid_theta.setPID(1, 0, 0)     # P control while steering
        self.pid_theta.setPID(con.P_steering, con.I_steering, con.D_steering)     # P control while steering
        self.pid_theta.setPoint(theta)
        rospy.logwarn("### PID: set target theta = " + str(theta) + " ###")

        
        # Adjust orientation first
        while not rospy.is_shutdown():
            angular = self.pid_theta.update(self.theta)
            if abs(angular) > 0.2:
                angular = angular/abs(angular)*0.2
            if abs(angular) < 0.05:
                break
            self.vel.linear.x = 0
            self.vel.angular.z = angular
            self.vel_pub.publish(self.vel)
            self.rate.sleep()

        # Have a rest
        self.stop()
        self.pid_theta.setPoint(theta)
        #self.pid_theta.setPID(0.5, 0.12, 1.2)  # PID control while moving
        self.pid_theta.setPID(con.P_moving, con.I_moving, con.D_moving)  # PID control while moving
        # Move to the target point
        while not rospy.is_shutdown():
            diff_x = x - self.x
            diff_y = y - self.y
            vector = np.array([diff_x, diff_y])
            linear = np.dot(vector, direction_vector) # projection
            if abs(linear) > 0.2:
                linear = linear/abs(linear)*0.2

            angular = self.pid_theta.update(self.theta)
            if abs(angular) > 0.2:
                angular = angular/abs(angular)*0.2

            if abs(linear) < 0.01 and abs(angular) < 0.01:

                self.angle_at_wp(con.waypoint_table, x, y)
                break
            self.vel.linear.x = 1.5*linear   # Here can adjust speed
            self.vel.angular.z = angular
            self.vel_pub.publish(self.vel)
            self.rate.sleep()
        self.stop()
    def stop(self):
        self.vel.linear.x = 0
        self.vel.angular.z = 0
        self.vel_pub.publish(self.vel)
        rospy.sleep(1)

    def odom_callback(self, msg):
        # Get (x, y, theta) specification from odometry topic
        quarternion = [msg.pose.pose.orientation.x,msg.pose.pose.orientation.y,\
                    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w]
        (roll, pitch, yaw) = tf.transformations.euler_from_quaternion(quarternion)
        self.theta = yaw
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        # Make messages saved and prompted in 5Hz rather than 100Hz
        self.counter += 1
        if self.counter == 20:
            self.counter = 0
            self.trajectory.append([self.x,self.y])
            #rospy.loginfo("odom: x=" + str(self.x) + ";  y=" + str(self.y) + ";  theta=" + str(self.theta))



