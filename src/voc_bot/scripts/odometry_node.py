#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from geometry_msgs.msg import TransformStamped, Quaternion
from tf2_ros import TransformBroadcaster
import math

class OdometryNode(Node):
    def __init__(self):
        super().__init__('odometry_node')
        
        self.declare_parameter('wheel_radius', 0.033)
        self.declare_parameter('wheel_base', 0.190)
        
        self.radius = self.get_parameter('wheel_radius').value
        self.base = self.get_parameter('wheel_base').value

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.subscription = self.create_subscription(JointState, '/joint_states', self.joint_callback, 10)

        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        
        self.last_l_rad = None
        self.last_r_rad = None
        self.last_time = self.get_clock().now()

    def joint_callback(self, msg):
        try:
            l_idx = msg.name.index('joint_left')
            r_idx = msg.name.index('joint_right')
            curr_l_rad = msg.position[l_idx]
            curr_r_rad = msg.position[r_idx]
        except ValueError:
            return

        current_time = self.get_clock().now()
        
        if self.last_l_rad is None:
            self.last_l_rad = curr_l_rad
            self.last_r_rad = curr_r_rad
            self.last_time = current_time
            return

        dt = (current_time - self.last_time).nanoseconds / 1e9
        if dt <= 0.0:
            return

        d_rad_l = curr_l_rad - self.last_l_rad
        d_rad_r = curr_r_rad - self.last_r_rad
        
        dist_l = d_rad_l * self.radius
        dist_r = d_rad_r * self.radius
        
        d_center = (dist_l + dist_r) / 2.0
        d_theta = (dist_r - dist_l) / self.base

        self.x += d_center * math.cos(self.th + d_theta / 2.0)
        self.y += d_center * math.sin(self.th + d_theta / 2.0)
        self.th += d_theta

        self.th = math.atan2(math.sin(self.th), math.cos(self.th))

        v_linear = d_center / dt
        v_angular = d_theta / dt

        t = TransformStamped()
        t.header.stamp = current_time.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        
        q_z = math.sin(self.th / 2.0)
        q_w = math.cos(self.th / 2.0)
        t.transform.rotation = Quaternion(x=0.0, y=0.0, z=q_z, w=q_w)
        self.tf_broadcaster.sendTransform(t)

        odom = Odometry()
        odom.header = t.header
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = t.transform.rotation
        
        odom.twist.twist.linear.x = v_linear
        odom.twist.twist.angular.z = v_angular
        self.odom_pub.publish(odom)

        self.last_l_rad = curr_l_rad
        self.last_r_rad = curr_r_rad
        self.last_time = current_time

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(OdometryNode())
    rclpy.shutdown()

if __name__ == '__main__':
    main()