#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import struct
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from olfaction_msgs.msg import GasSensor
from nav_msgs.msg import OccupancyGrid
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

class KernelDMVNode(Node):
    def __init__(self):
        super().__init__('gdm_node')
        
        # 1. Map Configuration Parameters
        self.resolution = 0.05   # <-- Changed from 0.2 to 0.05 (5cm pixels for high density)
        self.width = 400         # <-- Increased from 100 to 400 to maintain your 20-meter map area
        self.height = 400        # <-- Increased from 100 to 400 to maintain your 20-meter map area
        self.kernel_sigma = 0.15 # <-- Slightly lowered from 0.2 to match fine-grained grid mapping
        
        # --- JOURNAL MODEL HYPERPARAMETERS ---
        self.sigma_w = 1.0       # Scaling parameter (\sigma_{\Omega}) for confidence map
        
        # --- DYNAMIC JOURNAL BASELINE (r_0) ---
        # Per journal text: "r_0 to be the average of all our sensor readings"
        self.total_sensor_readings_sum = 0.0
        self.sensor_readings_count = 0
        self.r_0 = 0.0           # Instantiated baseline, updates dynamically
        self.v_0 = 0.0           # Baseline variance tracking
        
        # 2. Kernel DM+V Core Matrices
        self.W_map = np.zeros((self.height, self.width), dtype=np.float32)  # \Omega^k map
        self.R_map = np.zeros((self.height, self.width), dtype=np.float32)  # R^k map
        self.V_map = np.zeros((self.height, self.width), dtype=np.float32)  # Variance tracking map
        
        self.mean_map = np.full((self.height, self.width), self.r_0, dtype=np.float32)
        self.variance_map = np.full((self.height, self.width), self.v_0, dtype=np.float32)

        # --- SLAM MAP STORAGE ---
        self.slam_map_data = None
        self.slam_map_info = None

        # 3. ROS 2 TF & Topic Subscriptions
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # <-- UPDATED: Changed subscription from '/gas_sensor/voltage' to '/gas_sensor/ppm'
        self.subscription = self.create_subscription(GasSensor, '/gas_sensor/ppm', self.sensor_callback, 10)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
        
        self.cloud_pub = self.create_publisher(PointCloud2, '/gdm/rainbow_cloud', 10)
        self.timer = self.create_timer(1.0, self.publish_maps)
        
        self.get_logger().info("Boundary-Enforced Gas Mapping Node is ACTIVE and tuned to PPM data!")

    def map_callback(self, msg):
        """Saves the SLAM map to use as a mask and room boundary."""
        self.slam_map_info = msg.info
        self.slam_map_data = np.array(msg.data).reshape((msg.info.height, msg.info.width))

    def is_free_space(self, px, py):
        """Checks if a physical coordinate (px, py) is strictly inside a known free room space."""
        if self.slam_map_data is None or self.slam_map_info is None:
            return True
            
        # Explicit Coordinate Transformation using SLAM metadata origin properties
        mx = int((px - self.slam_map_info.origin.position.x) / self.slam_map_info.resolution)
        my = int((py - self.slam_map_info.origin.position.y) / self.slam_map_info.resolution)
        
        if 0 <= mx < self.slam_map_info.width and 0 <= my < self.slam_map_info.height:
            val = self.slam_map_data[my, mx]
            if 0 <= val < 50:  # Validates known explored free space cells exclusively
                return True
                
        return False

    def sensor_callback(self, msg):
        try:
            now = rclpy.time.Time()
            trans = self.tf_buffer.lookup_transform('map', 'base_footprint', now)
            rx = trans.transform.translation.x
            ry = trans.transform.translation.y
            
            cx = int((rx + (self.width * self.resolution) / 2) / self.resolution)
            cy = int((ry + (self.height * self.resolution) / 2) / self.resolution)
            reading = float(msg.raw)  # This cleanly reads the custom PPM float payload
            
            # --- UPDATE JOURNAL BASELINE (r_0) ---
            self.total_sensor_readings_sum += reading
            self.sensor_readings_count += 1
            self.r_0 = self.total_sensor_readings_sum / self.sensor_readings_count
            
            if 0 <= cx < self.width and 0 <= cy < self.height:
                self.update_kernel_dmv(cx, cy, reading)
                
        except TransformException as ex:
            self.get_logger().debug(f'TF Lookup Pending: {ex}')

    def update_kernel_dmv(self, cx, cy, reading):
        radius = int((3 * self.kernel_sigma) / self.resolution)
        
        # Precompute the strict Gaussian constant multiplier from Equation (8)
        gaussian_coefficient = 1.0 / (self.kernel_sigma * np.sqrt(2 * np.pi))
        
        for y in range(max(0, cy - radius), min(self.height, cy + radius)):
            for x in range(max(0, cx - radius), min(self.width, cx + radius)):
                
                px = (x * self.resolution) - (self.width * self.resolution) / 2.0
                py = (y * self.resolution) - (self.height * self.resolution) / 2.0
                
                # CROP INTERIOR: Keep kernel updates away from structural wall lines
                if not self.is_free_space(px, py):
                    continue
                
                dist = np.sqrt(((x - cx) * self.resolution)**2 + ((y - cy) * self.resolution)**2)
                
                # Equation (8): Univariate Kernel Gaussian function
                weight = gaussian_coefficient * np.exp(-(dist**2) / (2 * self.kernel_sigma**2))
                
                if weight > 0.001:
                    old_mean = self.mean_map[y, x]
                    
                    # Equation (9): Cumulative importance weight map
                    self.W_map[y, x] += weight
                    W_k = self.W_map[y, x]
                    
                    # Equation (10): Cumulative weighted readings map
                    self.R_map[y, x] += weight * reading
                    self.V_map[y, x] += weight * ((reading - old_mean) ** 2)
                    
                    # Equation (11): Confidence map computation
                    alpha = 1.0 - np.exp(-(W_k ** 2) / (self.sigma_w ** 2))
                    
                    # Equation (12): Estimated Mean Concentration
                    self.mean_map[y, x] = alpha * (self.R_map[y, x] / W_k) + (1.0 - alpha) * self.r_0
                    self.variance_map[y, x] = alpha * (self.V_map[y, x] / W_k) + (1.0 - alpha) * self.v_0

    def generate_point_cloud(self):
        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1)
        ]
        
        header = Header()
        header.frame_id = 'map'
        header.stamp = self.get_clock().now().to_msg()
        
        cloud_data = []
        max_val = np.max(self.mean_map) if np.max(self.mean_map) > 0 else 1.0

        for y in range(self.height):
            for x in range(self.width):
                px = (x * self.resolution) - (self.width * self.resolution) / 2.0
                py = (y * self.resolution) - (self.height * self.resolution) / 2.0
                
                # --- WALL COLLISION AND EXTENTS ENFORCEMENT ---
                if not self.is_free_space(px, py):
                    continue

                # --- GAS HEATMAP RENDERING ---
                if self.W_map[y, x] <= 0.001:
                    continue  # Leaves unexplored inner gaps empty

                gas_percentage = (self.mean_map[y, x] / max_val) * 100.0
                
                # Color inversion: No gas = 100 (Blue in RViz), Max gas = 0 (Red in RViz)
                intensity = 100.0 - gas_percentage
                pz = 0.01

                cloud_data.append(struct.pack('ffff', px, py, pz, intensity))

        cloud_bytes = b''.join(cloud_data)
        
        return PointCloud2(
            header=header,
            height=1,
            width=len(cloud_data),
            is_dense=False,
            is_bigendian=False,
            fields=fields,
            point_step=16,
            row_step=16 * len(cloud_data),
            data=cloud_bytes
        )

    def publish_maps(self):
        self.cloud_pub.publish(self.generate_point_cloud())

def main(args=None):
    rclpy.init(args=args)
    node = KernelDMVNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()