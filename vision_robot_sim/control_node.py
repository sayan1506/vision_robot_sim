#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
import math

class ControlNode(Node):
    def __init__(self):
        super().__init__("control_node")
        self.declare_parameter("forward_speed",      0.3)
        self.declare_parameter("turn_speed",         0.8)
        self.declare_parameter("watchdog_timeout",   1.0)
        self.declare_parameter("cmd_vel_rate",       10.0)
        self.declare_parameter("detection_topic",    "/color_detection")
        self.declare_parameter("cmd_vel_topic",      "/cmd_vel")
        self.declare_parameter("ultrasonic_topic",   "/ultrasonic/range")
        self.declare_parameter("stop_distance",      0.4)
        self.declare_parameter("slow_distance",      0.8)
        self.declare_parameter("color_act_distance", 2.5)

        self.forward_speed    = self.get_parameter("forward_speed").get_parameter_value().double_value
        self.turn_speed       = self.get_parameter("turn_speed").get_parameter_value().double_value
        self.watchdog_timeout = self.get_parameter("watchdog_timeout").get_parameter_value().double_value
        self.stop_dist        = self.get_parameter("stop_distance").get_parameter_value().double_value
        self.slow_dist        = self.get_parameter("slow_distance").get_parameter_value().double_value
        self.color_act_dist   = self.get_parameter("color_act_distance").get_parameter_value().double_value
        cmd_vel_rate          = self.get_parameter("cmd_vel_rate").get_parameter_value().double_value
        detection_topic       = self.get_parameter("detection_topic").get_parameter_value().string_value
        cmd_vel_topic         = self.get_parameter("cmd_vel_topic").get_parameter_value().string_value
        ultrasonic_topic      = self.get_parameter("ultrasonic_topic").get_parameter_value().string_value

        self._detection      = "NONE"
        self._last_msg_time  = self.get_clock().now()
        self._last_state     = None
        self._front_dist     = 999.0

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, depth=1)

        self.create_subscription(String, detection_topic, self.detection_cb, 10)
        self.create_subscription(LaserScan, ultrasonic_topic, self.lidar_cb, sensor_qos)
        self.cmd_vel_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.create_timer(1.0 / cmd_vel_rate, self.publish_cmd_vel)
        self.get_logger().info("[ControlNode] Ready - using center ray only")

    def detection_cb(self, msg):
        self._detection     = msg.data.strip().upper()
        self._last_msg_time = self.get_clock().now()

    def lidar_cb(self, msg):
        # Use ONLY the center ray (index 2 of 5) = straight ahead
        # This avoids false stops from side walls in narrow corridors
        ranges = msg.ranges
        if len(ranges) >= 3:
            mid = len(ranges) // 2
            r = ranges[mid]
            self._front_dist = r if (not math.isnan(r) and not math.isinf(r) and r > 0) else 999.0
        else:
            valid = [r for r in ranges if not math.isnan(r) and not math.isinf(r) and r > 0]
            self._front_dist = min(valid) if valid else 999.0

    def publish_cmd_vel(self):
        elapsed    = (self.get_clock().now() - self._last_msg_time).nanoseconds * 1e-9
        twist      = Twist()
        dist       = self._front_dist
        color      = self._detection
        color_near = dist <= self.color_act_dist

        if elapsed > self.watchdog_timeout:
            state = "STOPPED (watchdog)"

        # Wall very close + color -> spin in place
        elif dist < self.stop_dist and color == "GREEN" and color_near:
            twist.linear.x  = 0.0
            twist.angular.z = -self.turn_speed
            state = f"SPIN RIGHT (GREEN wall {dist:.2f}m)"

        elif dist < self.stop_dist and color == "RED" and color_near:
            twist.linear.x  = 0.0
            twist.angular.z = +self.turn_speed
            state = f"SPIN LEFT (RED wall {dist:.2f}m)"

        # Wall very close + no color -> emergency stop
        elif dist < self.stop_dist:
            twist.linear.x  = 0.0
            twist.angular.z = 0.0
            state = f"EMERGENCY STOP (no color {dist:.2f}m)"

        # Slowing zone + color -> slow turn
        elif dist < self.slow_dist and color == "GREEN" and color_near:
            twist.linear.x  = self.forward_speed * 0.4
            twist.angular.z = -self.turn_speed
            state = f"SLOW TURN RIGHT (GREEN {dist:.2f}m)"

        elif dist < self.slow_dist and color == "RED" and color_near:
            twist.linear.x  = self.forward_speed * 0.4
            twist.angular.z = +self.turn_speed
            state = f"SLOW TURN LEFT (RED {dist:.2f}m)"

        # Open + color -> full speed turn
        elif color == "GREEN" and color_near:
            twist.linear.x  = self.forward_speed
            twist.angular.z = -self.turn_speed
            state = f"CURVE RIGHT (GREEN {dist:.2f}m)"

        elif color == "RED" and color_near:
            twist.linear.x  = self.forward_speed
            twist.angular.z = +self.turn_speed
            state = f"CURVE LEFT (RED {dist:.2f}m)"

        # Default: drive forward
        else:
            twist.linear.x  = self.forward_speed
            twist.angular.z = 0.0
            state = f"FORWARD ({dist:.2f}m ahead, {color})"

        self.cmd_vel_pub.publish(twist)
        if state != self._last_state:
            self.get_logger().info(f"[ControlNode] {state}")
            self._last_state = state

def main(args=None):
    rclpy.init(args=args)
    node = ControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
