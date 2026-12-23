#!/usr/bin/env python3
"""Gait controller: /cmd_vel -> 12 servo position commands, with proximity reflex,
tip-over guard, optional autonomous exploration and pause-on-victim.

Topics
  sub  /cmd_vel                 geometry_msgs/Twist  (linear.x m/s, angular.z rad/s)
  sub  /snake/gait_mode         std_msgs/String      undulation|concertina|scan|straight|hold
  sub  /snake/range/us_front|us_left|us_right  sensor_msgs/Range
  sub  /snake/scan              sensor_msgs/LaserScan (explore mode)
  sub  /snake/imu/head          sensor_msgs/Imu
  sub  /snake/victim_alert      std_msgs/String  -> pause + head scan for `victim_pause_s`
  pub  /snake/joint_N/cmd_pos   std_msgs/Float64  (bridged to Gazebo JointPositionController)
  pub  /snake/gait_status       std_msgs/String
  pub  /snake/hazard_alert      std_msgs/String
"""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range, LaserScan, Imu
from std_msgs.msg import Float64, String

from snake_rescue_sim.gaits import SnakeGaits, proximity_reflex, free_space_heading


class GaitController(Node):
    def __init__(self):
        super().__init__("gait_controller")
        p = self.declare_parameter
        self.n = p("n_joints", 12).value
        self.rate = p("rate_hz", 50.0).value
        self.cmd_timeout = p("cmd_timeout_s", 1.0).value
        self.explore = p("explore", False).value
        self.explore_speed = p("explore_speed", 0.10).value
        self.use_reflex = p("proximity_reflex", True).value
        self.victim_pause = p("victim_pause_s", 8.0).value
        self.tip_limit = p("tip_over_rad", 0.7).value
        self.gaits = SnakeGaits(
            n_joints=self.n,
            amplitude=p("amplitude", 0.55).value,
            waves=p("waves", 1.2).value,
            joint_limit=p("joint_limit", 1.15).value,
            max_freq=p("max_freq_hz", 0.8).value,
            turn_sign=p("turn_sign", -1.0).value,
        )
        self.gaits.set_mode(p("mode", "undulation").value)

        self.pubs = [self.create_publisher(Float64, f"/snake/joint_{i}/cmd_pos", 10)
                     for i in range(1, self.n + 1)]
        self.status_pub = self.create_publisher(String, "/snake/gait_status", 10)
        self.hazard_pub = self.create_publisher(String, "/snake/hazard_alert", 10)

        self.cmd = Twist()
        self.last_cmd_t = -1e9
        self.ranges = {"us_front": math.inf, "us_left": math.inf, "us_right": math.inf}
        self.scan = None
        self.paused_until = 0.0
        self.mode_before_pause = None
        self.tipped = False
        self.backup_until = 0.0
        self.blocked_since = None

        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(String, "/snake/gait_mode", self.on_mode, 10)
        for k in self.ranges:
            self.create_subscription(Range, f"/snake/range/{k}",
                                     lambda m, k=k: self.ranges.__setitem__(k, m.range),
                                     qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/snake/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Imu, "/snake/imu/head", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(String, "/snake/victim_alert", self.on_victim, 10)
        self.last_t = None
        self.timer = self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info(f"gait '{self.gaits.mode}', explore={self.explore}")

    # --- callbacks ---
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, m):
        self.cmd = m
        self.last_cmd_t = self.now()

    def on_mode(self, m):
        try:
            self.gaits.set_mode(m.data.strip())
            self.get_logger().info(f"gait -> {m.data}")
        except ValueError as e:
            self.get_logger().warn(str(e))

    def on_scan(self, m):
        self.scan = m

    def on_imu(self, m):
        q = m.orientation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        tipped = abs(roll) > self.tip_limit or abs(pitch) > self.tip_limit
        if tipped and not self.tipped:
            self.hazard_pub.publish(String(data=json.dumps(
                {"type": "tip_over", "roll": round(roll, 2), "pitch": round(pitch, 2)})))
            self.get_logger().warn("head tipped over - motion stopped")
        self.tipped = tipped

    def on_victim(self, m):
        t = self.now()
        if t < self.paused_until:
            return
        self.paused_until = t + self.victim_pause
        self.mode_before_pause = self.gaits.mode
        self.gaits.set_mode("scan")
        self.get_logger().info(f"victim alert -> pausing {self.victim_pause:.0f}s for head scan")

    # --- main loop ---
    def tick(self):
        t = self.now()
        dt = 1.0 / self.rate if self.last_t is None else max(0.0, min(0.1, t - self.last_t))
        self.last_t = t

        if self.mode_before_pause and t >= self.paused_until:
            self.gaits.set_mode(self.mode_before_pause)
            self.mode_before_pause = None

        if t - self.last_cmd_t < self.cmd_timeout:
            v, w = self.cmd.linear.x, self.cmd.angular.z
            source = "teleop"
        elif self.explore:
            v, w = self.explore_speed, 0.0
            if self.scan is not None:
                a, _ = free_space_heading(self.scan.ranges, self.scan.angle_min, self.scan.angle_increment)
                w = 1.2 * a
            source = "explore"
        else:
            v, w, source = 0.0, 0.0, "idle"

        blocked = False
        if self.use_reflex and self.gaits.mode in ("undulation", "concertina"):
            v, w, blocked = proximity_reflex(v, w, self.ranges["us_front"],
                                             self.ranges["us_left"], self.ranges["us_right"])
        # explore: if jammed for 2 s, reverse for 2.5 s
        if source == "explore":
            if blocked:
                self.blocked_since = self.blocked_since or t
                if t - self.blocked_since > 2.0:
                    self.backup_until = t + 2.5
                    self.blocked_since = None
            else:
                self.blocked_since = None
            if t < self.backup_until:
                v, w = -0.08, 0.0

        if self.tipped:
            v, w = 0.0, 0.0
        if t < self.paused_until:
            v = 0.0

        q = self.gaits.step(dt, v, w)
        for pub, a in zip(self.pubs, q):
            pub.publish(Float64(data=float(a)))
        if int(t * 2) != int((t - dt) * 2):  # 2 Hz status
            self.status_pub.publish(String(data=json.dumps({
                "mode": self.gaits.mode, "source": source, "v": round(v, 3), "w": round(w, 3),
                "blocked": blocked, "tipped": self.tipped,
                "front_m": None if math.isinf(self.ranges["us_front"]) else round(self.ranges["us_front"], 2)})))


def main():
    rclpy.init()
    node = GaitController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
