import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped, PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class OdomPidNode(Node):
    """Computes IMU-fused Odometry + TF2 + RViz2 Path and runs closed-loop heading PID."""

    def __init__(self):
        super().__init__('odom_pid')

        self.declare_parameter('kp_heading', 1.8)
        self.declare_parameter('ki_heading', 0.05)
        self.declare_parameter('kd_heading', 0.15)
        self.declare_parameter('gyro_deadband', 0.015)

        self.kp = float(self.get_parameter('kp_heading').value)
        self.ki = float(self.get_parameter('ki_heading').value)
        self.kd = float(self.get_parameter('kd_heading').value)
        self.deadband = float(self.get_parameter('gyro_deadband').value)

        # State
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.gz = 0.0
        self.last_imu_t = None

        # Gyro bias calibration (first 50 samples)
        self.bias_samples = []
        self.gz_bias = 0.0
        self.calibrated = False

        # Target velocity & heading lock
        self.target_v = 0.0
        self.target_w = 0.0
        self.last_target_t = time.monotonic()
        self.heading_ref = 0.0
        self.heading_locked = False
        self.err_integral = 0.0
        self.prev_err = 0.0

        self.path_msg = Path()
        self.path_msg.header.frame_id = 'odom'

        self.imu_sub = self.create_subscription(Imu, '/imu/data', self.imu_cb, 20)
        self.target_sub = self.create_subscription(Twist, '/cmd_vel_target', self.target_cb, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 20)
        self.path_pub = self.create_publisher(Path, '/navbot/path', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_timer(0.05, self.control_loop)  # 20 Hz
        self.get_logger().info('Odom + Heading PID started (keep robot still ~1.5s for gyro calibration)')

    def target_cb(self, msg: Twist):
        self.target_v = msg.linear.x
        self.target_w = msg.angular.z
        self.last_target_t = time.monotonic()

    def imu_cb(self, msg: Imu):
        raw_gz = msg.angular_velocity.z
        if not self.calibrated:
            self.bias_samples.append(raw_gz)
            if len(self.bias_samples) >= 50:
                self.gz_bias = sum(self.bias_samples) / len(self.bias_samples)
                self.calibrated = True
                self.get_logger().info(f'MPU6050 gyro calibrated (bias={self.gz_bias:.4f} rad/s)')
            return

        now_t = time.monotonic()
        if self.last_imu_t is None:
            self.last_imu_t = now_t
            return

        dt = max(0.0, min(0.2, now_t - self.last_imu_t))
        self.last_imu_t = now_t

        gz_corr = raw_gz - self.gz_bias
        if abs(gz_corr) < self.deadband:
            gz_corr = 0.0
        self.gz = gz_corr

        # Integrate pose
        self.theta = wrap_angle(self.theta + self.gz * dt)
        v_est = self.target_v if (time.monotonic() - self.last_target_t < 0.5) else 0.0
        self.x += v_est * math.cos(self.theta) * dt
        self.y += v_est * math.sin(self.theta) * dt

        self.publish_odom_and_tf()

    def publish_odom_and_tf(self):
        now = self.get_clock().now().to_msg()
        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = now
        tf_msg.header.frame_id = 'odom'
        tf_msg.child_frame_id = 'base_link'
        tf_msg.transform.translation.x = self.x
        tf_msg.transform.translation.y = self.y
        tf_msg.transform.rotation.z = qz
        tf_msg.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf_msg)

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = self.target_v
        odom.twist.twist.angular.z = self.gz
        self.odom_pub.publish(odom)

        pose = PoseStamped()
        pose.header.stamp = now
        pose.header.frame_id = 'odom'
        pose.pose = odom.pose.pose
        self.path_msg.header.stamp = now
        self.path_msg.poses.append(pose)
        if len(self.path_msg.poses) > 1000:
            self.path_msg.poses.pop(0)
        self.path_pub.publish(self.path_msg)

    def control_loop(self):
        if not self.calibrated:
            return

        if time.monotonic() - self.last_target_t > 0.5:
            self.heading_locked = False
            self.err_integral = 0.0
            return

        cmd = Twist()
        cmd.linear.x = self.target_v

        # Closed-loop heading PID when driving straight (target_w == 0)
        if abs(self.target_w) < 1e-3 and abs(self.target_v) > 1e-3:
            if not self.heading_locked:
                self.heading_ref = self.theta
                self.heading_locked = True
                self.err_integral = 0.0
                self.prev_err = 0.0

            err = wrap_angle(self.heading_ref - self.theta)
            self.err_integral = max(-0.5, min(0.5, self.err_integral + err * 0.05))
            d_err = (err - self.prev_err) / 0.05
            self.prev_err = err
            cmd.angular.z = max(-1.5, min(1.5, self.kp * err + self.ki * self.err_integral + self.kd * d_err))
        else:
            self.heading_locked = False
            cmd.angular.z = self.target_w

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = OdomPidNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
