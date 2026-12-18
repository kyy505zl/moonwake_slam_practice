#!/usr/bin/env python3
"""Repeat a stop/straight/left-turn/straight/stop route in Corridor A."""

import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions


# End time in simulation seconds, forward m/s, yaw rad/s.
PHASES = (
    (3, 0.0, 0.0),
    (21, 0.15, 0.0),
    (28, 0.0, 0.22),
    (40, 0.15, 0.0),
    (43, 0.0, 0.0),
)


class CorridorDriver(Node):
    def __init__(self):
        super().__init__(
            "moonwake_corridor_driver", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)
        self.has_odometry = False
        self.create_subscription(
            Odometry, "/kiss/odometry", self.on_odometry, qos_profile_sensor_data
        )

    def on_odometry(self, message):
        self.has_odometry = message.header.frame_id == "odom_lidar"

    def send(self, speed, yaw):
        command = Twist()
        command.linear.x = speed
        command.angular.z = yaw
        self.publisher.publish(command)

    def run(self):
        deadline = time.monotonic() + 30
        while not (
            self.has_odometry and self.get_clock().now().nanoseconds
            and self.publisher.get_subscription_count()
        ):
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() > deadline:
                raise RuntimeError("等待 /clock、/kiss/odometry 或 /cmd_vel 订阅超时")

        start = previous = self.get_clock().now().nanoseconds
        last_tick = time.monotonic()
        for end, speed, yaw in PHASES:
            self.get_logger().info(f"截至仿真第 {end} 秒：v={speed} m/s, w={yaw} rad/s")
            while (previous - start) * 1e-9 < end:
                self.send(speed, yaw)
                rclpy.spin_once(self, timeout_sec=0.01)
                time.sleep(0.04)
                now = self.get_clock().now().nanoseconds
                if now < previous:
                    raise RuntimeError("仿真时钟回退，请从初始场景重新运行")
                if now > previous:
                    last_tick = time.monotonic()
                elif time.monotonic() - last_tick > 15:
                    raise RuntimeError("仿真时钟停止推进")
                previous = now


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    driver = CorridorDriver()
    try:
        driver.run()
    except KeyboardInterrupt:
        return 130
    except RuntimeError as error:
        driver.get_logger().error(str(error))
        return 1
    finally:
        driver.send(0.0, 0.0)
        time.sleep(0.1)
        driver.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
