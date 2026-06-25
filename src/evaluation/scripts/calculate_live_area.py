#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
import numpy as np

class LiveMapAreaCalculator(Node):
    def __init__(self):
        super().__init__('live_map_area_calculator')
        
        # Subscribe to the active live /map topic broadcasted by slam_toolbox
        # Using transient local QoS because maps are latched topics in ROS 2
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        self.subscription = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            map_qos
        )
        self.get_logger().info('Waiting for the completed live /map data message...')

    def map_callback(self, msg):
        # 1. Grab the active grid properties directly from RAM
        resolution = msg.info.resolution
        width = msg.info.width
        height = msg.info.height
        
        # 2. Convert raw map array to a NumPy data array
        # ROS 2 Occupancy Grid values: 0 = Free (White), 100 = Occupied (Black), -1 = Unknown (Gray)
        map_data = np.array(msg.data)
        
        # 3. Count only the fully explored free space pixels (value == 0)
        free_pixels = np.sum(map_data == 0)
        
        # 4. Compute physical layout area size
        pixel_area = resolution ** 2
        total_room_area = free_pixels * pixel_area
        
        print("\n==========================================")
        print("   LIVE DIRECT LiDAR AREA COMPUTATION     ")
        print("==========================================")
        print(f"Grid Cell Resolution : {resolution} m/pixel")
        print(f"Total Matrix Size    : {width} x {height} elements")
        print(f"Explored Free Pixels : {free_pixels}")
        print("------------------------------------------")
        print(f"COMPUTED ROOM AREA   : {total_room_area:.4f} m^2")
        print("==========================================\n")
        
        # Exit smoothly after printing the final results
        rclpy.shutdown()
        exit(0)

def main(args=None):
    rclpy.init(args=args)
    node = LiveMapAreaCalculator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

if __name__ == '__main__':
    main()