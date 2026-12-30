import math
import socket
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, Range


class Esp32BridgeNode(Node):
    """Bridges ROS 2 /cmd_vel and ESP32 TCP telemetry (/imu/data, /ultrasonic/range)."""

    def __init__(self):
        super().__init__('esp32_bridge')

        self.declare_parameter('esp32_ip', '192.168.137.240')
        self.declare_parameter('esp32_port', 8888)
        self.declare_parameter('wheel_track', 0.14)
        self.declare_parameter('max_wheel_speed', 0.45)
        self.declare_parameter('min_pwm', 90)
        self.declare_parameter('max_pwm', 255)

        self.esp32_ip = self.get_parameter('esp32_ip').value
        self.esp32_port = int(self.get_parameter('esp32_port').value)
        self.wheel_track = float(self.get_parameter('wheel_track').value)
        self.max_wheel_speed = float(self.get_parameter('max_wheel_speed').value)
        self.min_pwm = int(self.get_parameter('min_pwm').value)
        self.max_pwm = int(self.get_parameter('max_pwm').value)

        self.sock = None
        self.rx_buf = ''
        self.last_connect_try = 0.0

        self.target_v = 0.0
        self.target_w = 0.0
        self.last_cmd_time = time.monotonic()

        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_cb, 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 20)
        self.range_pub = self.create_publisher(Range, '/ultrasonic/range', 20)

        self.create_timer(0.05, self.send_motor_cmd)
        self.create_timer(0.02, self.poll_telemetry)

        self.get_logger().info(f'ESP32 TCP bridge targeting {self.esp32_ip}:{self.esp32_port}')

    def ensure_connected(self) -> bool:
        if self.sock is not None:
            return True
        now = time.monotonic()
        if now - self.last_connect_try < 1.0:
            return False
        self.last_connect_try = now
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(1.0)
            s.connect((self.esp32_ip, self.esp32_port))
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s.setblocking(False)
            self.sock = s
            self.rx_buf = ''
            self.get_logger().info(f'Connected to ESP32 at {self.esp32_ip}:{self.esp32_port}')
            return True
        except OSError as exc:
            self.get_logger().warn(f'TCP connect failed: {exc}', throttle_duration_sec=5.0)
            return False

    def drop_socket(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None

    def cmd_vel_cb(self, msg: Twist):
        self.target_v = msg.linear.x
        self.target_w = msg.angular.z
        self.last_cmd_time = time.monotonic()

    def speed_to_pwm(self, v_wheel: float) -> int:
        if abs(v_wheel) < 1e-3:
            return 0
        ratio = max(-1.0, min(1.0, v_wheel / self.max_wheel_speed))
        mag = self.min_pwm + abs(ratio) * (self.max_pwm - self.min_pwm)
        pwm = int(round(mag))
        return pwm if ratio > 0 else -pwm

    def send_motor_cmd(self):
        if not self.ensure_connected():
            return

        if time.monotonic() - self.last_cmd_time > 0.5:
            v, w = 0.0, 0.0
        else:
            v, w = self.target_v, self.target_w

        v_left = v - (w * self.wheel_track) / 2.0
        v_right = v + (w * self.wheel_track) / 2.0

        pwm_l = self.speed_to_pwm(v_left)
        pwm_r = self.speed_to_pwm(v_right)

        payload = f'{pwm_l},{pwm_r}\n'.encode('ascii')
        try:
            self.sock.sendall(payload)
        except OSError as exc:
            self.get_logger().warn(f'TCP send error: {exc}', throttle_duration_sec=5.0)
            self.drop_socket()

    def poll_telemetry(self):
        if not self.ensure_connected():
            return

        try:
            chunk = self.sock.recv(1024)
            if not chunk:
                self.drop_socket()
                return
            self.rx_buf += chunk.decode('ascii', errors='ignore')
        except BlockingIOError:
            pass
        except OSError:
            self.drop_socket()
            return

        while '\n' in self.rx_buf:
            line, self.rx_buf = self.rx_buf.split('\n', 1)
            line = line.strip()
            if not line.startswith('T,'):
                continue

            parts = line.split(',')
            if len(parts) != 7:
                continue

            try:
                ax, ay, az = float(parts[1]), float(parts[2]), float(parts[3])
                gz = float(parts[4])
                dist_cm = float(parts[5])
                imu_ok = int(parts[6])
            except ValueError:
                continue

            now = self.get_clock().now().to_msg()

            if imu_ok == 1:
                imu_msg = Imu()
                imu_msg.header.stamp = now
                imu_msg.header.frame_id = 'imu_link'
                imu_msg.linear_acceleration.x = ax
                imu_msg.linear_acceleration.y = ay
                imu_msg.linear_acceleration.z = az
                imu_msg.angular_velocity.z = gz
                imu_msg.orientation_covariance[0] = -1.0
                self.imu_pub.publish(imu_msg)

            range_msg = Range()
            range_msg.header.stamp = now
            range_msg.header.frame_id = 'ultrasonic_link'
            range_msg.radiation_type = Range.ULTRASOUND
            range_msg.field_of_view = math.radians(15.0)
            range_msg.min_range = 0.02
            range_msg.max_range = 2.50
            range_msg.range = (dist_cm / 100.0) if dist_cm > 0 else float('inf')
            self.range_pub.publish(range_msg)


def main(args=None):
    rclpy.init(args=args)
    node = Esp32BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.drop_socket()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
