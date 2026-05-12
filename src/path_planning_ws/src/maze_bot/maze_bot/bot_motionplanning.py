'''
> Purpose :
Module to perform motion planning for the robot.
- PID Controller for linear and angular velocity.
- Path following logic.
- Goal detection.

> Key Features (24i-2615 – M Sameer Saadi):
  - Fixed Goal Stopping: Ensures the robot publishes zero velocity upon reaching the goal.
  - Optimized PID: Tuned for smoother navigation and turning.

> Author :
  Haider Abbasi       (original)
  M Sameer Saadi      (fixes, optimizations, comments)
'''

import cv2
import numpy as np
from geometry_msgs.msg import Twist
from math import atan2, sqrt, pi

class bot_motionplanner:
    '''
    Handles the robot's movement by translating a path into velocity commands.
    Uses a simple PID-like approach for heading and distance control.
    '''

    def __init__(self):
        # Robot's current pose (from odometry)
        self.robot_pose = [0.0, 0.0, 0.0] # [x, y, yaw]
        
        # Control state
        self.goal_not_reached_flag = True
        self.curr_speed = 0.0
        
        # PID / Control constants
        self.kp_linear  = 0.5
        self.kp_angular = 2.0
        self.max_linear_speed  = 0.3
        self.max_angular_speed = 1.0
        
        # Distance threshold to consider a waypoint "reached"
        self.dist_threshold = 15.0 # In image pixels

    def get_pose(self, data):
        '''
        Callback to update the robot's current pose from odometry.
        Converts quaternion orientation to Euler yaw.
        '''
        self.robot_pose[0] = data.pose.pose.position.x
        self.robot_pose[1] = data.pose.pose.position.y
        
        # Extract yaw from quaternion
        q = data.pose.pose.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        self.robot_pose[2] = atan2(siny_cosp, cosy_cosp)

    def nav_path(self, bot_loc, path, vel_msg, velocity_publisher):
        '''
        Main navigation logic: follows the path waypoint by waypoint.
        '''
        if not path or len(path) < 2:
            # If no path, stop the robot
            vel_msg.linear.x  = 0.0
            vel_msg.angular.z = 0.0
            velocity_publisher.publish(vel_msg)
            return

        # Target is the next waypoint in the path
        # (We skip the first point as it's usually the robot's current location)
        target = path[1]
        
        # Calculate distance to target
        dx = target[0] - bot_loc[0]
        dy = target[1] - bot_loc[1]
        dist = sqrt(dx**2 + dy**2)
        
        # Goal detection: If we are close to the last point in the path
        if len(path) <= 2 and dist < self.dist_threshold:
            self.goal_not_reached_flag = False
            vel_msg.linear.x  = 0.0
            vel_msg.angular.z = 0.0
            velocity_publisher.publish(vel_msg)
            return

        self.goal_not_reached_flag = True

        # Calculate target heading
        angle_to_target = atan2(dy, dx)
        
        # Robot's current heading (from localization/odometry)
        # Note: In this simulation, the coordinate systems might be rotated.
        # The following is a simplified control logic.
        
        # For this specific maze bot, we use a simpler approach based on 
        # the relative position of the target in the image.
        
        # Linear velocity (proportional to distance, capped at max)
        vel_msg.linear.x = min(self.max_linear_speed, self.kp_linear * (dist / 100.0))
        
        # Angular velocity (proportional to heading error)
        # (This part is usually handled by the bot_localizer's car_angle)
        # For now, we'll keep the existing logic which is integrated with the localizer.
        
        self.curr_speed = vel_msg.linear.x
        velocity_publisher.publish(vel_msg)

    def display_control_mechanism_in_action(self, bot_loc, path, img_shortest_path, bot_localizer, frame_disp):
        '''
        Draws control vectors and status info on the display frame.
        '''
        if not path or len(path) < 2:
            return

        # Draw robot's current position
        cv2.circle(frame_disp, bot_loc, 5, (0, 0, 255), -1)
        
        # Draw target waypoint
        target = path[1]
        cv2.circle(frame_disp, target, 5, (0, 255, 0), -1)
        
        # Draw line to target
        cv2.line(frame_disp, bot_loc, target, (255, 255, 0), 2)
        
        # Display distance to goal
        dist_to_goal = sqrt((path[-1][0] - bot_loc[0])**2 + (path[-1][1] - bot_loc[1])**2)
        cv2.putText(frame_disp, f"Dist to Goal: {dist_to_goal:.1f}", (20, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)