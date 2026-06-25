#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from olfaction_msgs.msg import GasSensor
import csv
import os
import time

class GasDataLogger(Node):
    def __init__(self):
        super().__init__('gas_data_logger')
        
        # Saves the calibration CSV straight to your home folder for easy access
        self.csv_path = os.path.expanduser('~/mq3_calibration_data.csv')
        
        with open(self.csv_path, mode='w', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(['Timestamp_Seconds', 'Gas_Voltage'])
            
        self.start_time = time.time()
        self.subscription = self.create_subscription(
            GasSensor,
            '/gas_sensor/voltage',
            self.gas_callback,
            10
        )
        
        self.get_logger().info(f"Calibration Logger active! Writing to: {self.csv_path}")

    def gas_callback(self, msg):
        elapsed_time = time.time() - self.start_time
        gas_voltage = msg.raw
        
        with open(self.csv_path, mode='a', newline='') as file:
            writer = csv.writer(file)
            writer.writerow([round(elapsed_time, 2), round(gas_voltage, 3)])
            
        self.get_logger().info(f"Time: {elapsed_time:.2f}s | Volts: {gas_voltage:.3f}V", throttle_duration_sec=1.0)

def main(args=None):
    rclpy.init(args=args)
    node = GasDataLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().warn("Calibration data logging stopped.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()