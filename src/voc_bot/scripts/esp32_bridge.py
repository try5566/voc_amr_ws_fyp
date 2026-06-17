#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from olfaction_msgs.msg import GasSensor 
from std_srvs.srv import Empty
import tf2_ros
import serial
import math
import time

class ESP32Bridge(Node):
    def __init__(self):
        super().__init__('esp32_bridge')
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('wheel_radius', 0.035) 
        self.declare_parameter('wheel_base', 0.1885)  
        
        port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value
        self.radius = self.get_parameter('wheel_radius').value
        self.base = self.get_parameter('wheel_base').value

        # Joint Positions (for RViz wheel spinning animation)
        self.left_position_rad = 0.0
        self.right_position_rad = 0.0

        # Robot Odometry Positions (X, Y, and Heading Theta)
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0

        self.last_time = self.get_clock().now()

        try:
            self.ser = serial.Serial(port, baud, timeout=0.05)
            self.get_logger().info(f"Connected to ESP32 on {port}")
            time.sleep(1.0)
            self.trigger_hardware_reset()
        except Exception as e:
            self.get_logger().error(f"Failed to connect: {e}")

        # Subscriptions and Publishers
        self.subscription = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.gas_pub = self.create_publisher(GasSensor, '/gas_sensor/voltage', 10)
        
        # TF Broadcaster for Tracking Movement in RViz
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.reset_service = self.create_service(Empty, 'reset_encoders', self.reset_encoders_callback)
        
        # Run loop at 20Hz (50ms) to ensure smooth tracking data
        self.timer = self.create_timer(0.05, self.update_robot_data)

    def trigger_hardware_reset(self):
        if hasattr(self, 'ser') and self.ser.is_open:
            self.get_logger().info("Sending reset command 'Z' to ESP32 Hardware...")
            self.ser.write(b"Z\n")
            self.ser.flush()
            self.left_position_rad = 0.0
            self.right_position_rad = 0.0
            self.x = 0.0
            self.y = 0.0
            self.th = 0.0
            self.last_time = self.get_clock().now()

    def reset_encoders_callback(self, request, response):
        self.get_logger().warn("Terminal Request Received: Resetting Encoders!")
        self.trigger_hardware_reset()
        return response

    def cmd_vel_callback(self, msg):
        target_max_speed = 0.1  
        raw_linear_x = msg.linear.x
        raw_angular_z = msg.angular.z

        if raw_linear_x > target_max_speed:
            raw_linear_x = target_max_speed
        elif raw_linear_x < -target_max_speed:
            raw_linear_x = -target_max_speed

        vel_left_mps = raw_linear_x - (raw_angular_z * self.base / 2.0)
        vel_right_mps = raw_linear_x + (raw_angular_z * self.base / 2.0)

        rad_s_left = vel_left_mps / self.radius
        rad_s_right = vel_right_mps / self.radius

        command = f"L{rad_s_left:.2f},{rad_s_right:.2f}\n"
        if hasattr(self, 'ser') and self.ser.is_open:
            self.ser.write(command.encode('utf-8'))

    def update_robot_data(self):
        if not (hasattr(self, 'ser') and self.ser.is_open):
            return

        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        
        if dt <= 0.0:
            return

        line = None
        while self.ser.in_waiting > 0:
            try:
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()
            except Exception:
                continue

        if line and line.startswith('E'):
            try:
                # 1. Isolate the debug message string cleanly first without destroying data payload
                if " | # DEBUG -> " in line:
                    parts_debug = line.split(" | # DEBUG -> ")
                    self.get_logger().info(f"CONTROL LOG -> {parts_debug[1]}")
                    clean_telemetry_line = parts_debug[0]
                else:
                    clean_telemetry_line = line

                # 2. Safely parse out the Gas Sensor readings from the remaining string
                if " | G:" in clean_telemetry_line:
                    encoder_part, gas_part = clean_telemetry_line.split(" | G:")
                    
                    try:
                        current_gas_reading = round(float(gas_part), 3)
                        
                        gas_msg = GasSensor()
                        gas_msg.header.stamp = current_time.to_msg()
                        gas_msg.header.frame_id = 'base_footprint'
                        gas_msg.raw = float(current_gas_reading)
                        self.gas_pub.publish(gas_msg)
                    except ValueError:
                        pass
                else:
                    encoder_part = clean_telemetry_line

                # 3. Cleanly unpack velocity indices for the wheels
                parts = encoder_part[1:].split(',')
                if len(parts) == 2:
                    actual_left_vel = float(parts[0])
                    actual_right_vel = float(parts[1])

                    self.left_position_rad += actual_left_vel * dt
                    self.right_position_rad += actual_right_vel * dt

                    joint_msg = JointState()
                    joint_msg.header.stamp = current_time.to_msg()
                    joint_msg.name = ['joint_left', 'joint_right']
                    joint_msg.position = [self.left_position_rad, self.right_position_rad]
                    joint_msg.velocity = [actual_left_vel, actual_right_vel]
                    
                    self.joint_pub.publish(joint_msg)

                    v_left = actual_left_vel * self.radius
                    v_right = actual_right_vel * self.radius

                    v_linear = (v_right + v_left) / 2.0
                    v_angular = (v_right - v_left) / self.base

                    self.get_logger().info(f"Speed: {v_linear:.2f} m/s", throttle_duration_sec=0.5)

                    delta_x = (v_linear * math.cos(self.th)) * dt
                    delta_y = (v_linear * math.sin(self.th)) * dt
                    delta_th = v_angular * dt

                    self.x += delta_x
                    self.y += delta_y
                    self.th += delta_th

                    q_z = math.sin(self.th / 2.0)
                    q_w = math.cos(self.th / 2.0)

                    t = TransformStamped()
                    t.header.stamp = current_time.to_msg()
                    t.header.frame_id = 'odom'
                    t.child_frame_id = 'base_footprint'
                    t.transform.translation.x = self.x
                    t.transform.translation.y = self.y
                    t.transform.translation.z = 0.0
                    t.transform.rotation.x = 0.0
                    t.transform.rotation.y = 0.0
                    t.transform.rotation.z = q_z
                    t.transform.rotation.w = q_w
                    self.tf_broadcaster.sendTransform(t)

                    odom_msg = Odometry()
                    odom_msg.header.stamp = current_time.to_msg()
                    odom_msg.header.frame_id = 'odom'
                    odom_msg.child_frame_id = 'base_footprint'
                    odom_msg.pose.pose.position.x = self.x
                    odom_msg.pose.pose.position.y = self.y
                    odom_msg.pose.pose.position.z = 0.0
                    odom_msg.pose.pose.orientation.x = 0.0
                    odom_msg.pose.pose.orientation.y = 0.0
                    odom_msg.pose.pose.orientation.z = q_z
                    odom_msg.pose.pose.orientation.w = q_w
                    odom_msg.twist.twist.linear.x = v_linear
                    odom_msg.twist.twist.angular.z = v_angular
                    self.odom_pub.publish(odom_msg)

                    self.last_time = current_time

            except Exception as e:
                self.get_logger().error(f"Odom calculation failure: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = ESP32Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()