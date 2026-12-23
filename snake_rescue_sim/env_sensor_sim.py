#!/usr/bin/env python3
"""Synthetic environmental sensors that Gazebo has no native model for.

Values are computed from the head position (ground-truth odometry) and the victim / gas-leak
positions written by tools/generate_world.py. Use them to exercise the fusion logic - they are
NOT physically simulated (no diffusion, no walls blocking sound or gas).

  /snake/co2_ppm    std_msgs/Float32  NDIR CO2 (e.g. SCD41): 420 ppm ambient + exhaled-breath plume
  /snake/gas_ppm    std_msgs/Float32  CH4 (e.g. MQ-4): broken gas line
  /snake/audio_db   std_msgs/Float32  microphone level: rubble noise + victim tapping/calling
"""
import math
import random

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32


class EnvSensorSim(Node):
    def __init__(self):
        super().__init__("env_sensor_sim")
        self.victims = self._pairs(self.declare_parameter("victim_xy", [0.0, 0.0]).value)
        self.gas = self._pairs(self.declare_parameter("gas_leak_xy", [100.0, 100.0]).value)
        self.co2_amp = self.declare_parameter("co2_peak_ppm", 2500.0).value
        self.co2_sigma = self.declare_parameter("co2_sigma_m", 0.7).value
        self.gas_amp = self.declare_parameter("gas_peak_ppm", 6000.0).value
        self.gas_sigma = self.declare_parameter("gas_sigma_m", 1.0).value
        self.xy = None
        self.rng = random.Random(1)
        self.create_subscription(Odometry, "/snake/odom", self.on_odom, 10)
        self.co2 = self.create_publisher(Float32, "/snake/co2_ppm", 10)
        self.gasp = self.create_publisher(Float32, "/snake/gas_ppm", 10)
        self.audio = self.create_publisher(Float32, "/snake/audio_db", 10)
        self.create_timer(0.2, self.tick)

    @staticmethod
    def _pairs(flat):
        return [(flat[i], flat[i + 1]) for i in range(0, len(flat) - 1, 2)]

    def on_odom(self, m):
        self.xy = (m.pose.pose.position.x, m.pose.pose.position.y)

    def tick(self):
        if self.xy is None:
            return
        x, y = self.xy
        t = self.get_clock().now().nanoseconds * 1e-9
        g = lambda d, s: math.exp(-d * d / (2 * s * s))
        dv = [math.hypot(x - vx, y - vy) for vx, vy in self.victims]
        co2 = 420.0 + sum(self.co2_amp * g(d, self.co2_sigma) for d in dv) + self.rng.gauss(0, 8)
        gas = sum(self.gas_amp * g(math.hypot(x - gx, y - gy), self.gas_sigma) for gx, gy in self.gas)
        gas = max(0.0, gas + self.rng.gauss(0, 5))
        # victims tap in bursts (3 knocks every ~6 s, staggered per victim)
        tap = 0.0
        for i, d in enumerate(dv):
            ph = (t + 2.1 * i) % 6.0
            if ph < 1.5 and (ph % 0.5) < 0.15:
                tap = max(tap, 40.0 * math.exp(-d / 1.5))
        noise_floor = 32.0 + self.rng.gauss(0, 1.5)
        audio = 10 * math.log10(10 ** (noise_floor / 10) + (10 ** ((30 + tap) / 10) if tap > 0 else 0))
        self.co2.publish(Float32(data=float(co2)))
        self.gasp.publish(Float32(data=float(gas)))
        self.audio.publish(Float32(data=float(audio)))


def main():
    rclpy.init()
    n = EnvSensorSim()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
