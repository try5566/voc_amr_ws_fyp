#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2, PointField
import sensor_msgs_py.point_cloud2 as pc2
import std_msgs.msg
import math

class GdmToPointCloud(Node):
    def __init__(self):
        super().__init__('gdm_to_pointcloud_relay')
        self.subscription = self.create_subscription(
            OccupancyGrid,
            '/gdm_map',
            self.listener_callback,
            10)
        self.publisher = self.create_publisher(PointCloud2, '/gdm_heatmap_cloud', 10)
        self.get_logger().info("GDM Rainbow Heatmap Relay Node Started!")

    def listener_callback(self, msg):
        points = []
        res = msg.info.resolution
        width = msg.info.width
        origin_x = msg.info.origin.position.x
        origin_y = msg.info.origin.position.y
        
        for y in range(msg.info.height):
            for x in range(width):
                index = x + y * width
                val = msg.data[index]
                
                # CRITICAL FIX: 
                # >= 0 includes clean air so the robot leaves a blue trail.
                # < 99 ignores structural boundaries/walls.
                # Ignores -1 (unexplored areas).
                if 0 <= val < 99: 
                    if math.isnan(val) or math.isinf(val):
                        continue

                    px = origin_x + (x + 0.5) * res
                    py = origin_y + (y + 0.5) * res
                    pz = 0.03  # Hover slightly above ground to prevent overlay flickering
                    
                    intensity = float(val)
                    points.append([px, py, pz, intensity])
                    
        if not points:
            # If nothing is mapped yet, publish an empty cloud to keep RViz clean
            header = std_msgs.msg.Header()
            header.stamp = self.get_clock().now().to_msg()
            header.frame_id = msg.header.frame_id
            fields = [
                PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
                PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
            ]
            empty_msg = pc2.create_cloud(header, fields, [])
            self.publisher.publish(empty_msg)
            return
            
        header = std_msgs.msg.Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = msg.header.frame_id
        
        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        
        pc2_msg = pc2.create_cloud(header, fields, points)
        self.publisher.publish(pc2_msg)

def main(args=None):
    rclpy.init(args=args)
    node = GdmToPointCloud()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()