''' 
maze_solver.py - Central Controller for ROS2 Maze Solving Robot

This node serves as the central controller for the maze-solving robot system.
It integrates multiple subsystems including localization, mapping, path planning,
and motion planning to navigate through complex maze environments.

Author: M.Sameer Saadi
ROS2 Version: Humble
Description: Advanced maze-solving robot with computer vision and path planning

> Key Features:
  1. Single Algorithm Mode: Runs one selected algorithm and shuts down
  2. Performance Results GUI: Displays a summary window upon completion
  3. Restored Full Visualization: Includes bot's view, speedometer, and algorithm name
  4. Corrected Performance Metrics: Tracks Computation Time (search) and Simulation Time (navigation)

> Subsystems Integrated:
  - bot_localizer: Estimates robot pose from overhead camera
  - bot_mapper: Converts maze image into a searchable graph
  - bot_pathplanner: Implements search algorithms (DFS, A*, etc.)
  - bot_motionplanner: Translates path into velocity commands (PID)

> Author Credits:
  Haider Abbasi       (original framework)
  M Sameer Saadi      (single run, auto-shutdown, metrics, GUI, comments)
'''

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
import cv2
from math import pi, cos, sin
import time
import os
import csv
import numpy as np

# Import custom modules
from .bot_localization import bot_localizer
from .bot_mapping import bot_mapper
from .bot_pathplanning import bot_pathplanner
from .bot_motionplanning import bot_motionplanner
from .utilities import Debugging
from . import config

from nav_msgs.msg import Odometry

# ── Configuration ────────────────────────────────────────────────────────
# Choose which algorithm to run.
# Options: [DFS, dijisktra, a_star, bfs, greedy_bfs, ucs]
SELECTED_ALGORITHM = "bfs"

# CSV file written to workspace root once the algorithm completes.
_WS_ROOT = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', '..', '..', '..')
)
CSV_OUTPUT_PATH = os.path.join(_WS_ROOT, '24i-2615_M_Sameer_Saadi_results.csv')
CSV_FIELDNAMES  = [
    'algorithm', 'computation_time_s', 'simulation_time_s',
    'peak_memory_bytes', 'nodes_expanded', 'path_length',
]

class maze_solver(Node):
    '''
    Main ROS2 Node for solving the maze.
    '''

    def __init__(self):
        super().__init__("maze_solving_node")

        # ── Publishers ───────────────────────────────────────────────────
        # Sends velocity commands to the robot
        self.velocity_publisher  = self.create_publisher(Twist, '/cmd_vel', 10)

        # ── Subscribers ──────────────────────────────────────────────────
        # Receives overhead camera feed for localization
        self.videofeed_subscriber = self.create_subscription(
            Image, '/upper_camera/image_raw', self.get_video_feed_cb, 10)
        
        # Receives robot's onboard camera feed
        self.bot_subscriber = self.create_subscription(
            Image, '/Botcamera/image_raw', self.process_data_bot, 10)
        
        # Receives robot's odometry (pose and speed)
        self.pose_subscriber = self.create_subscription(
            Odometry, '/odom', self.bot_motionplanner.get_pose, 10)
        self.vel_subscriber  = self.create_subscription(
            Odometry, '/odom', self.get_bot_speed, 10)
        
        # ── Timer ────────────────────────────────────────────────────────
        # Main control loop running at 5Hz (0.2s interval)
        self.timer  = self.create_timer(0.2, self.maze_solving)
        
        # ── Utilities ────────────────────────────────────────────────────
        self.bridge = CvBridge() # Converts ROS images to OpenCV
        self.vel_msg = Twist()   # Reusable velocity message

        # ── Subsystems ───────────────────────────────────────────────────
        self.bot_localizer    = bot_localizer()
        self.bot_mapper       = bot_mapper()
        self.bot_pathplanner  = bot_pathplanner()
        self.bot_motionplanner = bot_motionplanner()

        # ── State Variables ──────────────────────────────────────────────
        self.bot_speed   = 0
        self.bot_turning = 0
        self.sat_view    = np.zeros((100, 100, 3), dtype=np.uint8)
        self.bot_view    = np.zeros((100, 100, 3), dtype=np.uint8)
        self.debugging   = Debugging()

        self.sequence_done  = False
        self._goal_logged   = False
        self.metrics_log    = []
        
        # Timing state for performance tracking
        self.start_sim_time  = None

        self.get_logger().info(f"maze_solver started. Running algorithm: {SELECTED_ALGORITHM}")

    def get_video_feed_cb(self, data):
        '''Callback for overhead camera image.'''
        self.sat_view = self.bridge.imgmsg_to_cv2(data, 'bgr8')

    def process_data_bot(self, data):
        '''Callback for robot's onboard camera image.'''
        self.bot_view = self.bridge.imgmsg_to_cv2(data, 'bgr8')

    def get_bot_speed(self, data):
        '''Callback for odometry to extract linear and angular speed.'''
        self.bot_speed = -(data.twist.twist.linear.x)
        if self.bot_speed < 0.1:
            self.bot_speed = 0.05
        self.bot_turning = data.twist.twist.angular.z

    # ── Visualisation Helpers ──────────────────────────────────────────

    def overlay(self, image, overlay_img):
        '''Overlays one image onto another using a transparency mask.'''
        gray    = cv2.cvtColor(overlay_img, cv2.COLOR_BGR2GRAY)
        mask    = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY)[1]
        mask_inv = cv2.bitwise_not(mask)
        roi     = image
        img2    = overlay_img
        img1_bg = cv2.bitwise_and(roi, roi, mask=mask_inv)
        img2_fg = cv2.bitwise_and(img2, img2, mask=mask)
        image   = img1_bg + img2_fg
        return image

    def overlay_cropped(self, frame_disp, image_rot, crop_loc_row, crop_loc_col, overlay_cols):
        '''Overlays a cropped section of an image onto the main display.'''
        image_rot_cols = image_rot.shape[1]
        gray    = cv2.cvtColor(
            image_rot[:, image_rot_cols - overlay_cols:image_rot_cols], cv2.COLOR_BGR2GRAY)
        mask    = cv2.threshold(gray, 5, 255, cv2.THRESH_BINARY)[1]
        mask_inv = cv2.bitwise_not(mask)
        frame_overlay_cols = crop_loc_col + image_rot_cols
        roi  = frame_disp[crop_loc_row:crop_loc_row + image_rot.shape[0],
                           frame_overlay_cols - overlay_cols:frame_overlay_cols]
        img2 = image_rot[:, image_rot_cols - overlay_cols:image_rot_cols]
        img1_bg = cv2.bitwise_and(roi, roi, mask=mask_inv)
        img2_fg = cv2.bitwise_and(img2, img2, mask=mask)
        frame_disp[crop_loc_row:crop_loc_row + image_rot.shape[0],
                   frame_overlay_cols - overlay_cols:frame_overlay_cols] = img1_bg + img2_fg

    def overlay_live(self, frame_disp, overlay, overlay_map, overlay_path):
        '''Overlays live mapping and path planning debug info onto the main display.'''
        overlay_rot = cv2.rotate(overlay, cv2.ROTATE_90_CLOCKWISE)
        map_rot     = cv2.rotate(overlay_map, cv2.ROTATE_90_CLOCKWISE)
        image_rot   = cv2.rotate(overlay_path, cv2.ROTATE_90_CLOCKWISE)
        crop_loc_col = self.bot_localizer.transform_arr[0] + self.bot_mapper.crp_amt
        crop_loc_row = self.bot_localizer.transform_arr[1] + self.bot_mapper.crp_amt
        new_cols      = int(overlay_rot.shape[1] * config.debug_live_amount)
        new_path_cols = int(overlay_rot.shape[1] * config.debug_path_live_amount)
        new_map_cols  = int(overlay_rot.shape[1] * config.debug_map_live_amount)
        frame_disp[crop_loc_row:crop_loc_row + overlay_rot.shape[0],
                   crop_loc_col:crop_loc_col + new_cols] = overlay_rot[:, 0:new_cols]
        if config.debug_map_live_amount > 0:
            self.overlay_cropped(frame_disp, map_rot, crop_loc_row, crop_loc_col, new_map_cols)
        if config.debug_path_live_amount > 0:
            self.overlay_cropped(frame_disp, image_rot, crop_loc_row, crop_loc_col, new_path_cols)

    def draw_bot_speedo(self, image, bot_speed):
        '''Draws a semi-circular speedometer on the bot's camera view.'''
        height, width = image.shape[0:2]
        radius        = 100
        center        = (int(width / 2), height - 25)
        axes          = (radius, radius)
        thickness     = 10
        cv2.ellipse(image, center, axes, 0, 180, 360, (0, 0, 0), thickness)
        Estimted_line = np.zeros_like(image)
        max_speed     = 1.5
        angle         = -(((self.bot_speed / max_speed) * 180) + 90)
        speed_mph     = int((self.bot_speed / max_speed) * 200)
        length        = 300
        P1            = center
        P2 = (
            int(P1[0] + length * sin(angle * (pi / 180.0))),
            int(P1[1] + length * cos(angle * (pi / 180.0)))
        )
        cv2.line(Estimted_line, center, P2, (255, 255, 255), 3)
        meter_mask = np.zeros((image.shape[0], image.shape[1]), np.uint8)
        cv2.ellipse(meter_mask, center, axes, angle, 0, 360, 255, -1)
        Estimted_line = cv2.bitwise_and(Estimted_line, Estimted_line, mask=meter_mask)
        speed_clr = (0, 0, 0)
        if speed_mph < 20:
            speed_clr = (0, 255, 255)
        elif speed_mph < 40:
            speed_clr = (0, 255,  green)
        elif speed_mph < 60:
            speed_clr = (0, 140, 255)
        elif speed_mph >= 60:
            speed_clr = (0, 0, 255)
        cv2.putText(image, str(speed_mph), (center[0] + 30, center[1] - 20),
                    cv2.FONT_HERSHEY_PLAIN, 2, speed_clr, 3)
        image = self.overlay(image, Estimted_line)
        if self.bot_turning > 0.2:
            image = cv2.arrowedLine(image, (40, int(image.shape[0] / 2)),
                                     (10, int(image.shape[0] / 2)), (0, 140, 255), 13, tipLength=0.8)
        elif self.bot_turning < -0.2:
            image = cv2.arrowedLine(
                image, (image.shape[1] - 40, int(image.shape[0] / 2)),
                (image.shape[1] - 10, int(image.shape[0] / 2)), (0, 140, 255), 13, tipLength=0.8)
        return image

    # ── Shutdown and Metrics GUI ───────────────────────────────────────

    def _show_results_gui(self, metrics):
        '''
        Creates a GUI window showing the final performance metrics.
        Blocks execution until the user closes the window.
        '''
        # Create a dark background image
        h, w = 400, 600
        gui = np.zeros((h, w, 3), dtype=np.uint8)
        gui[:] = (30, 30, 30) # Dark gray

        # Draw header
        cv2.putText(gui, "PERFORMANCE RESULTS", (50, 50), cv2.FONT_HERSHEY_DUPLEX, 1.2, (0, 255, 255), 2)
        cv2.line(gui, (50, 70), (550, 70), (200, 200, 200), 1)

        # Draw metrics
        y_start = 120
        y_step = 40
        labels = [
            f"Algorithm: {metrics['algorithm']}",
            f"Computation Time: {metrics['computation_time_s']:.6f} s",
            f"Simulation Time: {metrics['simulation_time_s']:.2f} s",
            f"Peak Memory: {metrics['peak_memory_bytes']/1024.0:.1f} KB",
            f"Nodes Expanded: {metrics['nodes_expanded']}",
            f"Path Length: {metrics['path_length']}"
        ]

        for i, text in enumerate(labels):
            cv2.putText(gui, text, (70, y_start + i*y_step), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 1)

        cv2.putText(gui, "Press any key to close and exit...", (50, 370), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 1)

        cv2.imshow("Performance Summary", gui)
        cv2.waitKey(0) # Wait for key press
        cv2.destroyAllWindows()

    def _finish_and_shutdown(self, metrics):
        '''
        Final sequence: print metrics, export CSV, show GUI, and kill Gazebo.
        '''
        self.get_logger().info('--- GOAL REACHED! ---')
        
        # Print metrics to console
        print("\n" + "="*80)
        print("{:^80}".format("PERFORMANCE SUMMARY: " + SELECTED_ALGORITHM))
        print("="*80)
        header = "{:<15} | {:<15} | {:<12} | {:<10} | {:<10} | {:<10}".format(
            "Algorithm", "Comp Time (s)", "Sim Time (s)", "Mem (KB)", "Nodes", "Length")
        print(header)
        print("-" * len(header))
        print("{:<15} | {:<15.6f} | {:<12.2f} | {:<10.1f} | {:<10} | {:<10}".format(
            metrics['algorithm'], metrics['computation_time_s'], metrics['simulation_time_s'],
            metrics['peak_memory_bytes'] / 1024.0, metrics['nodes_expanded'], metrics['path_length']))
        print("="*80 + "\n")

        # Export CSV
        try:
            with open(CSV_OUTPUT_PATH, 'w', newline='') as f:
                writer = csv.DictWriter(f, fieldnames=CSV_FIELDNAMES)
                writer.writeheader()
                writer.writerow(metrics)
            self.get_logger().info(f'CSV exported to: {CSV_OUTPUT_PATH}')
        except Exception as e:
            self.get_logger().error(f'Failed to write CSV: {e}')

        # Show Results GUI (Blocks until user closes it)
        self._show_results_gui(metrics)

        # Kill Gazebo and Shutdown
        self.get_logger().info('Shutting down Gazebo and finishing...')
        os.system("pkill -f gazebo")
        time.sleep(1.0)
        os._exit(0)

    def maze_solving(self):
        '''
        Main control loop called by the timer.
        Executes Localization -> Mapping -> Path Planning -> Motion Planning.
        '''
        if self.sequence_done:
            return

        # [Stage 1: Localization]
        # Detect robot position and orientation from overhead camera
        frame_disp = self.sat_view.copy()
        if self.sat_view is not None and self.sat_view.shape[0] > 100:
            self.bot_localizer.localize_bot(self.sat_view, frame_disp)
        else:
            return
            
        # Initialize timing on first valid frame
        if self.start_sim_time is None:
            self.start_sim_time  = self.get_clock().now().nanoseconds * 1e-9
            self.get_logger().info("Timing started.")

        # [Stage 2: Mapping]
        # Convert the maze image into a graph of interconnected nodes
        self.bot_mapper.graphify(self.bot_localizer.maze_og)

        # [Stage 3: PathPlanning]
        # Find the shortest path from robot to goal using the selected algorithm
        start = self.bot_mapper.Graph.start
        end   = self.bot_mapper.Graph.end
        sim_time_s = self.get_clock().now().nanoseconds * 1e-9

        self.bot_pathplanner.find_path_nd_display(
            self.bot_mapper.Graph.graph, start, end, self.bot_mapper.maze,
            method=SELECTED_ALGORITHM, sim_time_s=sim_time_s
        )

        # [Stage 4: Motion Planning]
        # Translate the path into velocity commands (linear/angular)
        bot_loc = self.bot_localizer.loc_car
        path    = self.bot_pathplanner.path_to_goal
        self.bot_motionplanner.nav_path(bot_loc, path, self.vel_msg, self.velocity_publisher)

        # Goal detection
        if not self.bot_motionplanner.goal_not_reached_flag and not self._goal_logged:
            self._goal_logged = True
            
            # Calculate final metrics
            end_sim_time  = self.get_clock().now().nanoseconds * 1e-9
            
            metrics = self.bot_pathplanner.last_metrics.copy()
            
            # Use the search time from bot_pathplanner as "computation_time_s"
            metrics['computation_time_s'] = metrics.get('execution_time_s', 0.0)
            metrics['simulation_time_s']  = end_sim_time - self.start_sim_time
            
            # Remove old keys to avoid confusion in CSV
            if 'execution_time_s' in metrics: del metrics['execution_time_s']
            if 'sim_time_s' in metrics: del metrics['sim_time_s']
            
            # Stop the robot
            self.velocity_publisher.publish(Twist())
            
            # Finish and shut down
            self._finish_and_shutdown(metrics)

        # ── Visualisation ──────────────────────────────────────────────────
        # Draw path and control vectors on the display frame
        img_shortest_path = self.bot_pathplanner.img_shortest_path
        self.bot_motionplanner.display_control_mechanism_in_action(
            bot_loc, path, img_shortest_path, self.bot_localizer, frame_disp)

        # View bot_view on left of frame_disp
        try:
            bot_view = cv2.resize(
                self.bot_view,
                (int(frame_disp.shape[0] / 2), int(frame_disp.shape[1] / 2)))
            bot_view = bot_view[0:int(bot_view.shape[0] / 1.5), :]

            center_frame_disp     = int(frame_disp.shape[0] / 2)
            center_bot_view       = int(bot_view.shape[0] / 2)
            bot_offset            = center_frame_disp - center_bot_view

            bot_view = self.draw_bot_speedo(bot_view, self.bot_motionplanner.curr_speed)

            if config.debug_live:
                self.overlay_live(
                    frame_disp, img_shortest_path,
                    self.bot_mapper.maze_interestPts,
                    self.bot_pathplanner.choosen_route)

            orig_col = 40 + int(bot_view.shape[1] / 4)
            orig     = (orig_col, bot_offset - 10)
            cv2.putText(frame_disp, "Bot View", orig, cv2.FONT_HERSHEY_PLAIN, 2, (255, 0, 0), 3)

            # Show current algorithm name on frame
            algo_str = f"Algorithm: {SELECTED_ALGORITHM}"
            cv2.putText(frame_disp, algo_str, (20, 30),
                        cv2.FONT_HERSHEY_PLAIN, 1.5, (0, 255, 255), 2)

            # Draw border around bot view overlay
            frame_disp = cv2.rectangle(
                frame_disp,
                (20, bot_offset),
                (bot_view.shape[1] + 20, (bot_view.shape[0] + bot_offset)),
                (0, 0, 255), 12)
            frame_disp[bot_offset:(bot_view.shape[0] + bot_offset),
                        20:bot_view.shape[1] + 20] = bot_view

        except Exception:
            pass

        # Show the final composite frame
        cv2.imshow("Maze (Live)", frame_disp)
        cv2.waitKey(1)

def main(args=None):
    rclpy.init()
    node_obj = maze_solver()
    rclpy.spin(node_obj)
    rclpy.shutdown()

if __name__ == '__main__':
    main()