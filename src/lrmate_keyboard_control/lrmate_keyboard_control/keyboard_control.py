#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2025
# SPDX-License-Identifier: Apache-2.0

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import sys
import select
import tty
import termios


class KeyboardControl(Node):
    def __init__(self):
        super().__init__('keyboard_control')
        
        # Publisher for joint commands
        self.joint_pub = self.create_publisher(JointState, '/joint_commands', 10)
        
        # Joint names for LR Mate robot (6 DOF)
        self.joint_names = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6']
        
        # Current joint positions (radians)
        self.joint_positions = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        
        # Step size for incremental movement (radians)
        self.step_size = 0.1  # ~5.7 degrees
        
        # Store terminal settings
        self.settings = None
        try:
            if sys.stdin.isatty():
                self.settings = termios.tcgetattr(sys.stdin)
            else:
                self.get_logger().error('Not running in a terminal! Please run this node directly in a terminal.')
                self.get_logger().error('Use: ros2 run lrmate_keyboard_control keyboard_control')
                raise RuntimeError('Not running in a terminal')
        except Exception as e:
            self.get_logger().error(f'Failed to initialize terminal: {e}')
            raise
        
        self.get_logger().info('Keyboard Control Node Started!')
        self.print_instructions()
        
        # Timer to check for keyboard input
        self.timer = self.create_timer(0.1, self.check_keyboard)
    
    def print_instructions(self):
        """Print control instructions"""
        print("\n" + "="*60)
        print("FANUC LR Mate Keyboard Control")
        print("="*60)
        print("\nControls:")
        print("  1/q : J1 (Base) +/-")
        print("  2/w : J2 (Shoulder) +/-")
        print("  3/e : J3 (Elbow) +/-")
        print("  4/r : J4 (Wrist Roll) +/-")
        print("  5/t : J5 (Wrist Bend) +/-")
        print("  6/y : J6 (Wrist Twist) +/-")
        print("  h   : Home position (all zeros)")
        print("  +/- : Increase/Decrease step size")
        print("  ESC : Quit")
        print("="*60)
        print(f"\nCurrent step size: {self.step_size:.3f} rad ({self.step_size * 57.3:.1f} deg)")
        print("\n")
    
    def get_key(self):
        """Get a single keypress from stdin"""
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        if rlist:
            key = sys.stdin.read(1)
            # Check for ESC key
            if key == '\x1b':
                return 'ESC'
            return key
        else:
            return None
    
    def check_keyboard(self):
        """Check for keyboard input and update joint positions"""
        key = self.get_key()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        
        if key is None:
            return
        
        moved = False
        
        # Joint controls
        if key == '1':
            self.joint_positions[0] += self.step_size
            moved = True
        elif key == 'q':
            self.joint_positions[0] -= self.step_size
            moved = True
        elif key == '2':
            self.joint_positions[1] += self.step_size
            moved = True
        elif key == 'w':
            self.joint_positions[1] -= self.step_size
            moved = True
        elif key == '3':
            self.joint_positions[2] += self.step_size
            moved = True
        elif key == 'e':
            self.joint_positions[2] -= self.step_size
            moved = True
        elif key == '4':
            self.joint_positions[3] += self.step_size
            moved = True
        elif key == 'r':
            self.joint_positions[3] -= self.step_size
            moved = True
        elif key == '5':
            self.joint_positions[4] += self.step_size
            moved = True
        elif key == 't':
            self.joint_positions[4] -= self.step_size
            moved = True
        elif key == '6':
            self.joint_positions[5] += self.step_size
            moved = True
        elif key == 'y':
            self.joint_positions[5] -= self.step_size
            moved = True
        elif key == 'h':
            # Home position
            self.joint_positions = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
            self.get_logger().info('Moving to home position')
            moved = True
        elif key == '+' or key == '=':
            self.step_size = min(self.step_size + 0.01, 0.5)
            print(f"\nStep size: {self.step_size:.3f} rad ({self.step_size * 57.3:.1f} deg)\n")
        elif key == '-' or key == '_':
            self.step_size = max(self.step_size - 0.01, 0.01)
            print(f"\nStep size: {self.step_size:.3f} rad ({self.step_size * 57.3:.1f} deg)\n")
        elif key == 'ESC':
            self.get_logger().info('ESC pressed. Shutting down...')
            rclpy.shutdown()
            return
        
        # Publish joint command if a joint was moved
        if moved:
            self.publish_joint_command()
    
    def publish_joint_command(self):
        """Publish the current joint positions"""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = self.joint_positions
        
        self.joint_pub.publish(msg)
        
        # Print current joint positions
        print(f"\rJoints: ", end="")
        for i, (name, pos) in enumerate(zip(self.joint_names, self.joint_positions)):
            print(f"{name}:{pos:6.2f} ", end="")
        print("     ", end="", flush=True)
    
    def __del__(self):
        """Restore terminal settings on exit"""
        if self.settings is not None:
            try:
                termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
            except:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = None
    
    try:
        node = KeyboardControl()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Error: {e}")
    finally:
        # Restore terminal settings
        if node is not None and node.settings is not None:
            try:
                termios.tcsetattr(sys.stdin, termios.TCSADRAIN, node.settings)
            except:
                pass
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
