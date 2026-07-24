#!/usr/bin/env python3
"""
Local Control: Dynamic Avoidance and Reflex-Level Deceleration Overrides
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
import math

class DynamicAvoidanceNode(Node):
    def __init__(self):
        super().__init__('dynamic_avoidance_node')
        self.get_logger().info("=== Initializing Dynamic Local Avoidance Controller ===")
        
        # Subscribe to local costmap (Rolling window of live LiDAR data)
        self.costmap_sub = self.create_subscription(
            OccupancyGrid,
            '/local_costmap/costmap',
            self.costmap_callback,
            10
        )
        
        # Publish safe velocity commands to the motor controllers
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # Kinematic Constraints
        self.max_speed = 0.5        # m/s
        self.safe_distance = 1.0    # meters
        self.critical_threshold = 0.5 # meters

    def costmap_callback(self, msg):
        """
        Simulated proximity extraction from local costmap.
        In a full deployment, this processes the grid to find the nearest non-zero cell.
        """
        # Simulated distance to nearest unexpected obstacle (extracted from local costmap)
        distance_to_obstacle = self.extract_nearest_obstacle(msg)
        self.calculate_evasive_velocity(distance_to_obstacle)

    def extract_nearest_obstacle(self, costmap_msg):
        # Placeholder for 2D array parsing logic.
        # Returning a simulated closing distance for safety logic demonstration.
        return 0.8  

    def calculate_evasive_velocity(self, distance_to_obstacle):
        twist_msg = Twist()
        
        # Calculate proximity error
        error = distance_to_obstacle - self.safe_distance
        
        # Reflex-Level Safety Override using Hyperbolic Tangent (tanh)
        if error < self.critical_threshold:
            # Smoothly map closing distance to motor deceleration to prevent abrupt braking/skidding
            safe_speed = self.max_speed * math.tanh(max(0, error))
            twist_msg.linear.x = safe_speed
            self.get_logger().warn(f"DYNAMIC OBSTACLE DETECTED! Decelerating to {safe_speed:.2f} m/s")
        else:
            twist_msg.linear.x = self.max_speed
            self.get_logger().info("Path clear. Proceeding at optimal velocity.")
            
        self.cmd_vel_pub.publish(twist_msg)

def main(args=None):
    rclpy.init(args=args)
    avoidance_node = DynamicAvoidanceNode()
    
    try:
        rclpy.spin(avoidance_node)
    except KeyboardInterrupt:
        pass
        
    avoidance_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
