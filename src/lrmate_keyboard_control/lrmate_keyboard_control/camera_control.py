#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2025
# SPDX-License-Identifier: Apache-2.0

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Point
import cv2
import numpy as np
import random
import math


class CameraControl(Node):
    def __init__(self):
        super().__init__('camera_control')
        
        # Publisher for joint commands
        self.joint_pub = self.create_publisher(JointState, '/joint_commands', 10)
        
        # Publisher for goal marker (for visualization)
        self.goal_pub = self.create_publisher(Point, '/goal_position', 10)
        
        # Joint names for LR Mate robot (6 DOF)
        self.joint_names = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6']
        
        # Current joint positions (radians)
        self.current_joint_positions = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        
        # Robot parameters (LR Mate 200iD approximate)
        # Link lengths in meters (approximate for LR Mate 200iD)
        self.d1 = 0.330  # Base height
        self.a2 = 0.280  # Upper arm
        self.a3 = 0.280  # Forearm
        self.d6 = 0.080  # Wrist to flange
        
        # Joint limits (radians) - to prevent self-collision
        self.joint_limits = [
            (-3.14, 3.14),   # J1: base rotation
            (-1.57, 2.09),   # J2: shoulder (limited to avoid collision)
            (-2.27, 2.27),   # J3: elbow
            (-3.49, 3.49),   # J4: wrist roll
            (-2.09, 2.09),   # J5: wrist bend
            (-6.28, 6.28),   # J6: wrist twist
        ]
        
        # Workspace plane parameters - adjusted for better reachability
        self.plane_z = 0.35  # Fixed Z distance from robot base (meters) - lowered
        self.workspace_width = 0.25  # Width of workspace in meters - reduced
        self.workspace_height = 0.20  # Height of workspace in meters - reduced
        self.workspace_center_x = 0.35  # Center X offset from robot base - closer
        self.workspace_center_y = 0.0  # Center Y offset from robot base
        
        # Camera setup
        self.camera = cv2.VideoCapture(0)
        if not self.camera.isOpened():
            self.get_logger().error('Failed to open camera!')
            raise RuntimeError('Camera not available')
        
        # Set camera resolution
        self.camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        
        self.camera_width = int(self.camera.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.camera_height = int(self.camera.get(cv2.CAP_PROP_FRAME_HEIGHT))
        
        # Goal parameters
        self.current_goal_pixel = None  # (x, y) in camera coordinates
        self.current_goal_workspace = None  # (x, y, z) in robot workspace
        self.goal_reached = False
        self.goal_tolerance = 0.02  # 2cm tolerance for reaching goal
        
        # Movement parameters
        self.movement_speed = 0.05  # How fast to move toward goal
        self.is_moving = False
        
        self.get_logger().info('Camera Control Node Started!')
        self.get_logger().info(f'Camera resolution: {self.camera_width}x{self.camera_height}')
        self.get_logger().info(f'Workspace: {self.workspace_width}m x {self.workspace_height}m at Z={self.plane_z}m')
        
        # Generate first goal
        self.generate_new_goal()
        
        # Timer for camera processing and robot control
        self.timer = self.create_timer(0.05, self.control_loop)  # 20Hz
    
    def generate_new_goal(self):
        """Generate a random goal in one of the 4 quadrants"""
        # Choose random quadrant (0: top-left, 1: top-right, 2: bottom-left, 3: bottom-right)
        quadrant = random.randint(0, 3)
        
        # Calculate quadrant boundaries
        half_width = self.camera_width // 2
        half_height = self.camera_height // 2
        
        # Generate random position within the chosen quadrant (with some margin from edges)
        margin = 30
        if quadrant == 0:  # Top-left
            x = random.randint(margin, half_width - margin)
            y = random.randint(margin, half_height - margin)
        elif quadrant == 1:  # Top-right
            x = random.randint(half_width + margin, self.camera_width - margin)
            y = random.randint(margin, half_height - margin)
        elif quadrant == 2:  # Bottom-left
            x = random.randint(margin, half_width - margin)
            y = random.randint(half_height + margin, self.camera_height - margin)
        else:  # Bottom-right
            x = random.randint(half_width + margin, self.camera_width - margin)
            y = random.randint(half_height + margin, self.camera_height - margin)
        
        self.current_goal_pixel = (x, y)
        self.current_goal_workspace = self.pixel_to_workspace(x, y)
        self.goal_reached = False
        
        self.get_logger().info(f'New goal at quadrant {quadrant}: pixel ({x}, {y}) -> workspace ({self.current_goal_workspace[0]:.3f}, {self.current_goal_workspace[1]:.3f}, {self.current_goal_workspace[2]:.3f})')
        
        # Publish goal for visualization
        goal_msg = Point()
        goal_msg.x = self.current_goal_workspace[0]
        goal_msg.y = self.current_goal_workspace[1]
        goal_msg.z = self.current_goal_workspace[2]
        self.goal_pub.publish(goal_msg)
    
    def pixel_to_workspace(self, pixel_x, pixel_y):
        """Convert camera pixel coordinates to robot workspace coordinates"""
        # Normalize pixel coordinates to [0, 1]
        norm_x = pixel_x / self.camera_width
        norm_y = pixel_y / self.camera_height
        
        # Map to workspace coordinates
        # X: left to right in camera -> left to right in workspace
        workspace_x = self.workspace_center_x + (norm_x - 0.5) * self.workspace_width
        
        # Y: top to bottom in camera -> top to bottom in workspace (inverted)
        workspace_y = self.workspace_center_y + (0.5 - norm_y) * self.workspace_height
        
        # Z: fixed plane distance
        workspace_z = self.plane_z
        
        return (workspace_x, workspace_y, workspace_z)
    
    def inverse_kinematics_simple(self, target_x, target_y, target_z):
        """
        Simple inverse kinematics for reaching a point in space
        Returns joint angles [J1, J2, J3, J4, J5, J6]
        Uses elbow-up configuration to avoid self-collision
        """
        # J1: Base rotation (rotation around Z axis)
        j1 = math.atan2(target_y, target_x)
        
        # Distance in XY plane
        r = math.sqrt(target_x**2 + target_y**2)
        
        # Height relative to first joint
        h = target_z - self.d1
        
        # Distance from J2 to target
        d = math.sqrt(r**2 + h**2)
        
        # Check if target is reachable
        max_reach = self.a2 + self.a3
        min_reach = abs(self.a2 - self.a3)
        
        if d > max_reach:
            d = max_reach * 0.95  # Scale down to reachable distance
            self.get_logger().warn(f'Target too far, scaling to {d:.3f}m')
        elif d < min_reach:
            d = min_reach * 1.05
            self.get_logger().warn(f'Target too close, scaling to {d:.3f}m')
        
        # J3: Elbow angle (using cosine law) - ELBOW UP configuration
        cos_j3 = (d**2 - self.a2**2 - self.a3**2) / (2 * self.a2 * self.a3)
        cos_j3 = max(-1.0, min(1.0, cos_j3))  # Clamp to valid range
        j3 = math.acos(cos_j3)  # Positive angle for elbow-up (changed from - math.pi)
        
        # J2: Shoulder angle
        alpha = math.atan2(h, r)
        beta = math.atan2(self.a3 * math.sin(j3), self.a2 + self.a3 * math.cos(j3))
        j2 = alpha - beta
        
        # J4, J5, J6: Keep wrist joints at neutral for now
        j4 = 0.0
        j5 = 0.0
        j6 = 0.0
        
        # Apply joint limits
        joints = [j1, j2, j3, j4, j5, j6]
        for i in range(len(joints)):
            joints[i] = max(self.joint_limits[i][0], min(self.joint_limits[i][1], joints[i]))
        
        return joints
    
    def forward_kinematics_end_effector(self, joint_positions):
        """
        Calculate end effector position from joint angles
        Returns (x, y, z) position
        """
        j1, j2, j3, j4, j5, j6 = joint_positions
        
        # Calculate position (simplified FK)
        # After J1 rotation
        cos_j1 = math.cos(j1)
        sin_j1 = math.sin(j1)
        
        # After J2 rotation
        r_xy = self.a2 * math.cos(j2) + self.a3 * math.cos(j2 + j3)
        z = self.d1 + self.a2 * math.sin(j2) + self.a3 * math.sin(j2 + j3)
        
        # Final position
        x = r_xy * cos_j1
        y = r_xy * sin_j1
        
        return (x, y, z)
    
    def control_loop(self):
        """Main control loop"""
        # Read camera frame
        ret, frame = self.camera.read()
        if not ret:
            self.get_logger().warn('Failed to read camera frame')
            return
        
        # Flip frame horizontally for mirror effect
        frame = cv2.flip(frame, 1)
        
        # Draw quadrant lines
        half_width = self.camera_width // 2
        half_height = self.camera_height // 2
        cv2.line(frame, (half_width, 0), (half_width, self.camera_height), (255, 255, 255), 2)
        cv2.line(frame, (0, half_height), (self.camera_width, half_height), (255, 255, 255), 2)
        
        # Draw current goal
        if self.current_goal_pixel:
            cv2.circle(frame, self.current_goal_pixel, 20, (0, 255, 0), 3)
            cv2.circle(frame, self.current_goal_pixel, 5, (0, 255, 0), -1)
            
            # Draw goal info
            goal_text = f"Goal: ({self.current_goal_workspace[0]:.2f}, {self.current_goal_workspace[1]:.2f}, {self.current_goal_workspace[2]:.2f})"
            cv2.putText(frame, goal_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        
        # Calculate current end effector position
        current_pos = self.forward_kinematics_end_effector(self.current_joint_positions)
        
        # Draw current position info
        pos_text = f"Current: ({current_pos[0]:.2f}, {current_pos[1]:.2f}, {current_pos[2]:.2f})"
        cv2.putText(frame, pos_text, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        
        # Check if goal is reached
        if self.current_goal_workspace and not self.goal_reached:
            distance = math.sqrt(
                (current_pos[0] - self.current_goal_workspace[0])**2 +
                (current_pos[1] - self.current_goal_workspace[1])**2 +
                (current_pos[2] - self.current_goal_workspace[2])**2
            )
            
            # Draw distance
            dist_text = f"Distance: {distance*1000:.1f}mm"
            cv2.putText(frame, dist_text, (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
            
            if distance < self.goal_tolerance:
                self.goal_reached = True
                self.get_logger().info('Goal reached! Generating new goal...')
                cv2.putText(frame, "GOAL REACHED!", (self.camera_width//2 - 100, self.camera_height//2), 
                           cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 3)
                cv2.imshow('Camera Control', frame)
                cv2.waitKey(1000)  # Pause for 1 second
                self.generate_new_goal()
            else:
                # Move toward goal
                target_joints = self.inverse_kinematics_simple(
                    self.current_goal_workspace[0],
                    self.current_goal_workspace[1],
                    self.current_goal_workspace[2]
                )
                
                # Smooth movement: interpolate toward target
                for i in range(len(self.current_joint_positions)):
                    diff = target_joints[i] - self.current_joint_positions[i]
                    self.current_joint_positions[i] += diff * self.movement_speed
                
                # Publish joint command
                self.publish_joint_command()
        
        # Show frame
        cv2.imshow('Camera Control', frame)
        cv2.waitKey(1)
    
    def publish_joint_command(self):
        """Publish the current joint positions"""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = self.current_joint_positions
        
        self.joint_pub.publish(msg)
    
    def __del__(self):
        """Cleanup"""
        if hasattr(self, 'camera'):
            self.camera.release()
        cv2.destroyAllWindows()


def main(args=None):
    rclpy.init(args=args)
    node = None
    
    try:
        node = CameraControl()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Error: {e}")
    finally:
        if node is not None:
            node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
