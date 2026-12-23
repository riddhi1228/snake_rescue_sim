#!/usr/bin/env python3
"""Turns the ray-fan 'raw' scans of the ultrasonic and ToF sensors into sensor_msgs/Range
(the closest echo inside the cone), like the real HC-SR04 / VL53L0X would report.

  /snake/us/<name>_raw  (LaserScan) -> /snake/range/<name>  (Range, ULTRASOUND)
  /snake/tof/<name>_raw (LaserScan) -> /snake/range/<name>  (Range, INFRARED)
  /snake/proximity_min  (std_msgs/Float32) closest obstacle around the body
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Float32

US = ["us_front", "us_left", "us_right"]
TOF = ["tof_m3_left", "tof_m3_right", "tof_m6_left", "tof_m6_right", "tof_m9_left",
       "tof_m9_right", "tof_m12_left", "tof_m12_right", "tof_tail"]


class ProximityNode(Node):
    def __init__(self):
        super().__init__("proximity_node")
        self.latest = {}
        self.pubs = {}
        for name in US + TOF:
            kind = "us" if name in US else "tof"
            self.pubs[name] = self.create_publisher(Range, f"/snake/range/{name}", qos_profile_sensor_data)
            self.create_subscription(LaserScan, f"/snake/{kind}/{name}_raw",
                                     lambda m, n=name, k=kind: self.on_scan(m, n, k), qos_profile_sensor_data)
        self.min_pub = self.create_publisher(Float32, "/snake/proximity_min", 10)
        self.create_timer(0.1, self.publish_min)

    def on_scan(self, m, name, kind):
        valid = [r for r in m.ranges if math.isfinite(r) and m.range_min <= r <= m.range_max]
        r = Range()
        r.header = m.header
        r.header.frame_id = f"{name}_link"
        r.radiation_type = Range.ULTRASOUND if kind == "us" else Range.INFRARED
        r.field_of_view = 0.52 if kind == "us" else 0.44
        r.min_range = m.range_min
        r.max_range = m.range_max
        r.range = min(valid) if valid else math.inf   # REP-117: +inf = nothing in range
        self.latest[name] = r.range
        self.pubs[name].publish(r)

    def publish_min(self):
        if self.latest:
            self.min_pub.publish(Float32(data=float(min(self.latest.values()))))


def main():
    rclpy.init()
    n = ProximityNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
