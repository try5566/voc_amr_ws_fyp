#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from olfaction_msgs.msg import GasSensor  # <-- UPDATED: Custom message import
import tf2_ros
import numpy as np

from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy

class GDMGeneratorNode(Node):
    def __init__(self):
        super().__init__('gdm_generator_node')
        
        # --- Parameters ---
        self.declare_parameter('sigma', 0.5) 
        self.declare_parameter('publish_rate', 2.0) 
        self.sigma = self.get_parameter('sigma').value
        
        # --- Variables ---
        self.map_topic_name = '/map'  # Adheres directly to Equation 13 (-1, 0, 100)
        self.map_info = None
        self.base_map_matrix = None
        self.gdm_numerator = None
        self.gdm_denominator = None
        
        # Fixed tracking ranges to avoid mathematical division compression locks
        self.max_gas_observed = -9999.0 
        self.min_gas_observed = 9999.0
        self.gas_received_count = 0
        
        # --- TF2 Setup ---
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # --- Strict SLAM Map QoS Profile ---
        map_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )
        
        # --- Subscribers & Publishers ---
        self.map_sub = self.create_subscription(OccupancyGrid, self.map_topic_name, self.map_callback, map_qos)
        
        # <-- UPDATED: Listening to the new PPM topic and message type
        self.gas_sub = self.create_subscription(GasSensor, '/gas_sensor/ppm', self.gas_callback, 10) 
        
        self.gdm_pub = self.create_publisher(OccupancyGrid, '/gdm_map', map_qos)
        
        # --- Timer for Publishing ---
        publish_rate = self.get_parameter('publish_rate').value
        self.timer = self.create_timer(publish_rate, self.publish_gdm)
        
        self.get_logger().info(f"GDM Generator Node Started. Listening to {self.map_topic_name}...")

    def map_callback(self, msg):
        """ Runs when SLAM updates the physical background environment """
        if self.map_info is None:
            self.get_logger().info("🎉 SUCCESS! Connected to SLAM map. Initializing calculation grids...")

        self.map_info = msg.info
        width = self.map_info.width
        height = self.map_info.height
        self.base_map_matrix = np.array(msg.data, dtype=np.int8).reshape((height, width))
        
        if self.gdm_numerator is None or self.gdm_numerator.shape != self.base_map_matrix.shape:
            self.gdm_numerator = np.zeros((height, width), dtype=np.float32)
            self.gdm_denominator = np.zeros((height, width), dtype=np.float32)
            
            res = self.map_info.resolution
            origin_x = self.map_info.origin.position.x
            origin_y = self.map_info.origin.position.y
            
            x_idx = np.arange(width)
            y_idx = np.arange(height)
            self.grid_x_m = origin_x + (x_idx * res) + (res / 2.0)
            self.grid_y_m = origin_y + (y_idx * res) + (res / 2.0)
            self.mesh_x, self.mesh_y = np.meshgrid(self.grid_x_m, self.grid_y_m)

    def gas_callback(self, msg):
        """ Runs every time a new gas reading is received """
        self.gas_received_count += 1
        
        # <-- UPDATED: Extracting data from the 'raw' field of the custom message
        gas_val = msg.raw 
        
        if self.gdm_numerator is None:
            return 
            
        # Update our global math tracking ranges safely in real-time
        if gas_val > self.max_gas_observed: self.max_gas_observed = gas_val
        if gas_val < self.min_gas_observed: self.min_gas_observed = gas_val

        try:
            # Look up exactly where the gas interaction occurs relative to the global map frame
            now = rclpy.time.Time()
            trans = self.tf_buffer.lookup_transform('map', 'base_footprint', now)
            
            robot_x = trans.transform.translation.x
            robot_y = trans.transform.translation.y
            
            # Compute Gaussian Kernel Distribution
            dist_sq = (self.mesh_x - robot_x)**2 + (self.mesh_y - robot_y)**2
            kernel = np.exp(-dist_sq / (2.0 * self.sigma**2))
            
            # Cumulative updates
            self.gdm_numerator += (kernel * gas_val)
            self.gdm_denominator += kernel
            
            # --- LIVE DIAGNOSTIC STREAM (Updated to say PPM) ---
            self.get_logger().info(f"📥 Live Input -> Sensor: {gas_val:.2f} PPM | Min: {self.min_gas_observed:.2f} PPM | Max: {self.max_gas_observed:.2f} PPM", throttle_duration_sec=1.5)
            
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            pass

    def publish_gdm(self):
        """ Periodically calculates GDM and outputs data to RViz """
        if self.gdm_numerator is None or self.map_info is None:
            pub_info = self.get_publishers_info_by_topic(self.map_topic_name)
            self.get_logger().warn(f"⏳ Waiting for data map. Target: '{self.map_topic_name}' | Active Publishers Seen: {len(pub_info)} | Gas Readings Dropped: {self.gas_received_count}", throttle_duration_sec=4.0)
            return
            
        # Compute Kernel Mean array
        safe_denom = np.where(self.gdm_denominator > 0.001, self.gdm_denominator, 1.0)
        mean_gdm = self.gdm_numerator / safe_denom
        unexplored_mask = self.gdm_denominator <= 0.001
        
        # Calculate dynamic range safely to protect color definitions
        range_val = self.max_gas_observed - self.min_gas_observed
        if range_val <= 0.01: 
            range_val = 1.0  # Fallback buffer if values are identical initially
        
        # Scale values cleanly between 0 and 100 for the final OccupancyGrid representation
        normalized_gdm = ((mean_gdm - self.min_gas_observed) / range_val) * 100.0
        normalized_gdm = np.clip(normalized_gdm, 0, 100)
        gdm_int8 = normalized_gdm.astype(np.int8)
        
        # --- Strict Adherence to Equation 13 ---
        # Mask out values over walls (>50) or unexplored space (==-1) to maintain clean visuals
        wall_mask = (self.base_map_matrix > 50)
        gdm_int8[unexplored_mask] = -1
        gdm_int8[wall_mask] = 100  # Walls remain rendered as obstacles on our color layer
        
        gdm_msg = OccupancyGrid()
        gdm_msg.header.stamp = self.get_clock().now().to_msg()
        gdm_msg.header.frame_id = 'map'
        gdm_msg.info = self.map_info
        gdm_msg.data = gdm_int8.flatten().tolist()
        
        self.gdm_pub.publish(gdm_msg)
        self.get_logger().info(f"🟢 Color Grid updated! Range: {self.min_gas_observed:.2f} PPM - {self.max_gas_observed:.2f} PPM", throttle_duration_sec=6.0)

def main(args=None):
    rclpy.init(args=args)
    node = GDMGeneratorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()