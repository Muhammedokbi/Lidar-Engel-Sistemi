#!/usr/bin/env python3

import math
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import String


class CommandReporter(Node):
    """Convert isolated Nav2 velocity commands into readable instructions.

    This node never publishes geometry_msgs/Twist. It only publishes text.
    """

    def __init__(self) -> None:
        super().__init__('nav2_command_reporter')

        self.declare_parameter(
            'input_topic',
            '/nav2_dry_run/cmd_vel',
        )
        self.declare_parameter(
            'instruction_topic',
            '/nav2_dry_run/instruction',
        )
        self.declare_parameter(
            'plan_topic',
            '/plan',
        )
        self.declare_parameter(
            'plan_summary_topic',
            '/nav2_dry_run/plan_summary',
        )
        self.declare_parameter('wheelbase_m', 1.74)
        self.declare_parameter('report_rate_hz', 2.0)
        self.declare_parameter('stale_timeout_s', 1.0)
        self.declare_parameter('linear_deadband_mps', 0.01)
        self.declare_parameter('angular_deadband_radps', 0.01)

        self.input_topic = str(
            self.get_parameter('input_topic').value
        )
        instruction_topic = str(
            self.get_parameter('instruction_topic').value
        )
        plan_topic = str(
            self.get_parameter('plan_topic').value
        )
        plan_summary_topic = str(
            self.get_parameter('plan_summary_topic').value
        )

        self.wheelbase_m = float(
            self.get_parameter('wheelbase_m').value
        )
        report_rate_hz = float(
            self.get_parameter('report_rate_hz').value
        )
        self.stale_timeout_s = float(
            self.get_parameter('stale_timeout_s').value
        )
        self.linear_deadband_mps = float(
            self.get_parameter('linear_deadband_mps').value
        )
        self.angular_deadband_radps = float(
            self.get_parameter('angular_deadband_radps').value
        )

        if self.wheelbase_m <= 0.0:
            raise ValueError('wheelbase_m must be greater than zero')
        if report_rate_hz <= 0.0:
            raise ValueError('report_rate_hz must be greater than zero')

        self.latest_cmd: Optional[Twist] = None
        self.latest_cmd_time = None
        self.last_instruction = ''

        self.instruction_pub = self.create_publisher(
            String,
            instruction_topic,
            10,
        )
        self.plan_summary_pub = self.create_publisher(
            String,
            plan_summary_topic,
            10,
        )

        self.create_subscription(
            Twist,
            self.input_topic,
            self.command_callback,
            20,
        )
        self.create_subscription(
            Path,
            plan_topic,
            self.plan_callback,
            10,
        )

        self.create_timer(
            1.0 / report_rate_hz,
            self.report_timer_callback,
        )

        self.get_logger().info(
            'Nav2 dry-run command reporter started.\n'
            f'  Input command: {self.input_topic}\n'
            f'  Wheelbase: {self.wheelbase_m:.3f} m\n'
            '  This node does NOT publish Twist commands.'
        )

    def command_callback(self, msg: Twist) -> None:
        self.latest_cmd = msg
        self.latest_cmd_time = self.get_clock().now()

    def report_timer_callback(self) -> None:
        if self.latest_cmd is None or self.latest_cmd_time is None:
            self.publish_instruction(
                'NAV2 KOMUTU BEKLENİYOR | Araç komutu üretilmedi.'
            )
            return

        age = (
            self.get_clock().now() - self.latest_cmd_time
        ).nanoseconds / 1e9

        if age > self.stale_timeout_s:
            self.publish_instruction(
                f'DUR | Son Nav2 komutu {age:.1f} saniye önce geldi; '
                'komut zaman aşımına uğradı.'
            )
            return

        v = float(self.latest_cmd.linear.x)
        w = float(self.latest_cmd.angular.z)

        v_zero = abs(v) < self.linear_deadband_mps
        w_zero = abs(w) < self.angular_deadband_radps

        if v_zero and w_zero:
            self.publish_instruction(
                'DUR | Hız: 0.00 m/s | Direksiyon: 0.0°'
            )
            return

        if v_zero and not w_zero:
            side = 'SOLA' if w > 0.0 else 'SAĞA'
            self.publish_instruction(
                f'GEÇERSİZ ACKERMANN İSTEĞİ | Yerinde {side} dönme | '
                f'Yaw hızı: {math.degrees(w):.1f}°/s | '
                'Araç yerinde dönememeli.'
            )
            return

        motion = 'İLERİ' if v > 0.0 else 'GERİ'
        speed = abs(v)

        if w_zero:
            self.publish_instruction(
                f'{motion} DÜZ | Hız: {speed:.2f} m/s | '
                'Direksiyon: 0.0° | Dönüş yarıçapı: sonsuz'
            )
            return

        # Bicycle-model conversion:
        # omega = v * tan(delta) / wheelbase
        steering_rad = math.atan(self.wheelbase_m * w / v)
        steering_deg = math.degrees(steering_rad)
        turn_radius = abs(v / w)

        steering_side = 'SOLA' if steering_deg > 0.0 else 'SAĞA'
        vehicle_yaw_side = 'SOLA' if w > 0.0 else 'SAĞA'

        self.publish_instruction(
            f'{motion} | Hız: {speed:.2f} m/s | '
            f'Direksiyon: {steering_side} {abs(steering_deg):.1f}° | '
            f'Araç yönelimi: {vehicle_yaw_side} '
            f'{abs(math.degrees(w)):.1f}°/s | '
            f'Dönüş yarıçapı: {turn_radius:.2f} m'
        )

    def publish_instruction(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.instruction_pub.publish(msg)

        # Avoid repeating identical console lines continuously.
        if text != self.last_instruction:
            self.get_logger().info(text)
            self.last_instruction = text

    def plan_callback(self, msg: Path) -> None:
        poses = msg.poses
        if len(poses) < 2:
            summary = (
                f'PLAN | Frame: {msg.header.frame_id} | '
                f'Nokta sayısı: {len(poses)} | Yetersiz plan verisi'
            )
            self.publish_plan_summary(summary)
            return

        total_length = 0.0
        forward_segments = 0
        reverse_segments = 0
        direction_changes = 0
        previous_direction = 0

        for index in range(len(poses) - 1):
            first = poses[index].pose
            second = poses[index + 1].pose

            dx = second.position.x - first.position.x
            dy = second.position.y - first.position.y
            segment_length = math.hypot(dx, dy)
            total_length += segment_length

            if segment_length < 1e-6:
                continue

            yaw = self.quaternion_to_yaw(
                first.orientation.x,
                first.orientation.y,
                first.orientation.z,
                first.orientation.w,
            )

            heading_x = math.cos(yaw)
            heading_y = math.sin(yaw)
            direction_dot = dx * heading_x + dy * heading_y
            direction = 1 if direction_dot >= 0.0 else -1

            if direction > 0:
                forward_segments += 1
            else:
                reverse_segments += 1

            if previous_direction != 0 and direction != previous_direction:
                direction_changes += 1
            previous_direction = direction

        start = poses[0].pose.position
        goal = poses[-1].pose.position

        summary = (
            f'PLAN | Frame: {msg.header.frame_id} | '
            f'Uzunluk: {total_length:.2f} m | '
            f'Nokta: {len(poses)} | '
            f'İleri segment: {forward_segments} | '
            f'Geri segment: {reverse_segments} | '
            f'Yön değişimi: {direction_changes} | '
            f'Başlangıç: ({start.x:.2f}, {start.y:.2f}) | '
            f'Hedef: ({goal.x:.2f}, {goal.y:.2f})'
        )
        self.publish_plan_summary(summary)

    def publish_plan_summary(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.plan_summary_pub.publish(msg)
        self.get_logger().info(text)

    @staticmethod
    def quaternion_to_yaw(
        x: float,
        y: float,
        z: float,
        w: float,
    ) -> float:
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None

    try:
        node = CommandReporter()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().fatal(f'Command reporter failed: {exc}')
        raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
