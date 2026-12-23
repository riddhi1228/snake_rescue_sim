#!/usr/bin/env python3
"""Victim detection by sensor fusion.

  thermal camera  -> skin-temperature blobs (305.5-315 K); rejects hot debris (>320 K)
  depth camera    -> range to the blob (fallback: 2D lidar)
  odometry        -> blob position in the odom/map frame, tracked over frames
  CO2 / audio     -> raise confidence (breathing, tapping)

Publishes
  /snake/victim_alert    std_msgs/String (JSON, once per confirmed victim)
  /snake/hazard_alert    std_msgs/String (JSON: hot_surface, gas)
  /snake/victims         visualization_msgs/MarkerArray (odom frame)
  /snake/thermal/overlay sensor_msgs/Image rgb8 (false colour + boxes) for the operator
and writes a JSON report (parameter report_path) every time a victim is confirmed.
"""
import json
import math
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Float32, String
from visualization_msgs.msg import Marker, MarkerArray

from snake_rescue_sim import thermal as th


def quat_rotate(q, v):
    x, y, z, w = q
    vx, vy, vz = v
    # v' = v + 2w(q x v) + 2 q x (q x v)
    cx, cy, cz = y * vz - z * vy, z * vx - x * vz, x * vy - y * vx
    cx2, cy2, cz2 = y * cz - z * cy, z * cx - x * cz, x * cy - y * cx
    return (vx + 2 * (w * cx + cx2), vy + 2 * (w * cy + cy2), vz + 2 * (w * cz + cz2))


class VictimDetector(Node):
    def __init__(self):
        super().__init__("victim_detector")
        p = self.declare_parameter
        self.t_lo = p("skin_min_k", 305.5).value
        self.t_hi = p("skin_max_k", 315.0).value
        self.hot_k = p("hot_surface_k", 320.0).value
        self.res = p("thermal_resolution", 0.01).value
        self.th_hfov = p("thermal_hfov", 0.995).value
        self.th_pos = p("thermal_xyz", [0.1005, 0.0, 0.043]).value
        self.d_hfov = p("depth_hfov", 1.2).value
        self.d_pos = p("depth_xyz", [0.1005, -0.010, 0.058]).value
        self.min_area = p("min_blob_px", 6).value
        self.merge_m = p("merge_radius_m", 0.6).value
        self.confirm_hits = p("confirm_hits", 3).value
        self.gas_alarm = p("gas_alarm_ppm", 1000.0).value
        self.report_path = os.path.expanduser(p("report_path", "~/snake_victim_report.json").value)

        self.odom = None
        self.depth = None
        self.scan = None
        self.co2 = 420.0
        self.audio = 30.0
        self.gas = 0.0
        self.tracks = []
        self.last_hazard = {}

        self.create_subscription(Image, "/snake/thermal/image", self.on_thermal, qos_profile_sensor_data)
        self.create_subscription(Image, "/snake/depth/image", self.on_depth, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/snake/scan", lambda m: setattr(self, "scan", m), qos_profile_sensor_data)
        self.create_subscription(Odometry, "/snake/odom", lambda m: setattr(self, "odom", m), 10)
        self.create_subscription(Float32, "/snake/co2_ppm", lambda m: setattr(self, "co2", m.data), 10)
        self.create_subscription(Float32, "/snake/audio_db", lambda m: setattr(self, "audio", m.data), 10)
        self.create_subscription(Float32, "/snake/gas_ppm", self.on_gas, 10)
        self.alert_pub = self.create_publisher(String, "/snake/victim_alert", 10)
        self.hazard_pub = self.create_publisher(String, "/snake/hazard_alert", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/snake/victims", 10)
        self.overlay_pub = self.create_publisher(Image, "/snake/thermal/overlay", 5)
        self.create_timer(1.0, self.publish_markers)
        self.get_logger().info(f"victim detector ready, skin band {self.t_lo}-{self.t_hi} K")

    # ---------- inputs ----------
    def on_depth(self, m):
        if m.encoding.lower() not in ("32fc1",):
            return
        self.depth = (np.frombuffer(bytes(m.data), dtype="<f4").reshape(m.height, m.width), m.width, m.height)

    def on_gas(self, m):
        self.gas = m.data
        if m.data > self.gas_alarm:
            self.hazard("gas", {"ch4_ppm": round(m.data), "pct_LEL": round(100 * m.data / 50000.0, 1)})

    def hazard(self, kind, extra, period=5.0):
        now = time.monotonic()
        if now - self.last_hazard.get(kind, -1e9) < period:
            return
        self.last_hazard[kind] = now
        d = {"type": kind, **extra, **self.head_xy()}
        self.hazard_pub.publish(String(data=json.dumps(d)))
        self.get_logger().warn(f"HAZARD {d}")

    def head_xy(self):
        if self.odom is None:
            return {}
        pp = self.odom.pose.pose.position
        return {"robot_x": round(pp.x, 2), "robot_y": round(pp.y, 2)}

    # ---------- range to a thermal pixel ----------
    def range_for(self, az, el):
        if self.depth is not None:
            img, w, h = self.depth
            # shift angles from thermal to depth camera origin (small baseline, assume ~1 m target)
            u, v = th.angles_to_pixel(az, el, w, h, self.d_hfov)
            u, v = int(round(u)), int(round(v))
            if 0 <= u < w and 0 <= v < h:
                win = img[max(0, v - 2):v + 3, max(0, u - 2):u + 3]
                good = win[np.isfinite(win) & (win > 0.05)]
                if good.size:
                    return float(np.median(good)), "depth"
        if self.scan is not None and self.scan.angle_increment > 0:
            k = int(round((az - self.scan.angle_min) / self.scan.angle_increment))
            if 0 <= k < len(self.scan.ranges) and math.isfinite(self.scan.ranges[k]):
                return max(0.05, self.scan.ranges[k] - 0.13), "lidar"
        return None, None

    # ---------- main ----------
    def on_thermal(self, m):
        if m.encoding.lower() not in ("mono16", "16uc1"):
            self.get_logger().warning(f"unexpected thermal encoding {m.encoding}", once=True)
            return
        k = th.l16_to_kelvin(m.data, m.width, m.height, self.res, bool(m.is_bigendian))
        blobs = th.find_blobs(k, self.t_lo, self.t_hi, self.min_area)
        hot = th.find_blobs(k, self.hot_k, 2000.0, 4)
        if hot:
            az, _ = th.pixel_to_angles(hot[0]["u"], hot[0]["v"], m.width, m.height, self.th_hfov)
            self.hazard("hot_surface", {"t_max_k": round(hot[0]["t_max"], 1), "bearing_deg": round(math.degrees(az))})

        overlay = th.false_color(k)
        for b in hot:
            th.draw_box(overlay, b["bbox"], (255, 255, 255))
        for b in blobs:
            th.draw_box(overlay, b["bbox"], (0, 255, 0))
            self.handle_blob(b, m.width, m.height)
        out = Image()
        out.header = m.header
        out.height, out.width, out.encoding, out.step = m.height, m.width, "rgb8", m.width * 3
        out.data = overlay.tobytes()
        self.overlay_pub.publish(out)

    def handle_blob(self, b, w, h):
        if self.odom is None:
            return
        az, el = th.pixel_to_angles(b["u"], b["v"], w, h, self.th_hfov)
        d, src = self.range_for(az, el)
        if d is None or d > 6.0:
            return
        local = (self.th_pos[0] + d, self.th_pos[1] + d * math.tan(az), self.th_pos[2] + d * math.tan(el))
        o = self.odom.pose.pose
        q = (o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w)
        r = quat_rotate(q, local)
        pos = np.array([o.position.x + r[0], o.position.y + r[1], o.position.z + r[2]])

        now = time.monotonic()
        for tr in self.tracks:
            if np.linalg.norm(tr["pos"][:2] - pos[:2]) < self.merge_m:
                tr["pos"] = 0.8 * tr["pos"] + 0.2 * pos
                tr["hits"] += 1
                tr["last"] = now
                tr["t_max"] = max(tr["t_max"], b["t_max"])
                break
        else:
            tr = {"id": len(self.tracks) + 1, "pos": pos, "hits": 1, "first": now, "last": now,
                  "t_max": b["t_max"], "confirmed": False}
            self.tracks.append(tr)

        if not tr["confirmed"] and tr["hits"] >= self.confirm_hits:
            tr["confirmed"] = True
            thermal_s = min(1.0, b["area"] / 40.0) * (1.0 if 306.5 <= b["t_max"] <= 312.0 else 0.7)
            co2_s = min(1.0, max(0.0, (self.co2 - 500.0) / 1000.0))
            audio_s = min(1.0, max(0.0, (self.audio - 36.0) / 15.0))
            conf = round(0.6 * thermal_s + 0.25 * co2_s + 0.15 * audio_s, 2)
            tr["alert"] = {"victim_id": tr["id"], "x": round(float(tr["pos"][0]), 2),
                           "y": round(float(tr["pos"][1]), 2), "z": round(float(tr["pos"][2]), 2),
                           "skin_temp_k": round(tr["t_max"], 1), "range_m": round(d, 2), "range_src": src,
                           "co2_ppm": round(self.co2), "audio_db": round(self.audio, 1),
                           "confidence": conf, "frame": "odom",
                           "sim_time": round(self.get_clock().now().nanoseconds * 1e-9, 1)}
            self.alert_pub.publish(String(data=json.dumps(tr["alert"])))
            self.get_logger().warn(f"VICTIM CONFIRMED {tr['alert']}")
            self.write_report()

    def write_report(self):
        try:
            with open(self.report_path, "w") as f:
                json.dump([t["alert"] for t in self.tracks if t.get("confirmed")], f, indent=2)
        except OSError as e:
            self.get_logger().warn(f"could not write report: {e}")

    def publish_markers(self):
        ma = MarkerArray()
        for tr in self.tracks:
            if not tr["confirmed"]:
                continue
            for kind in (Marker.SPHERE, Marker.TEXT_VIEW_FACING):
                mk = Marker()
                mk.header.frame_id = "odom"
                mk.header.stamp = self.get_clock().now().to_msg()
                mk.ns = "victims"
                mk.id = tr["id"] * 2 + (kind == Marker.TEXT_VIEW_FACING)
                mk.type = kind
                mk.pose.position.x, mk.pose.position.y = float(tr["pos"][0]), float(tr["pos"][1])
                mk.pose.position.z = 0.25 if kind == Marker.SPHERE else 0.6
                mk.pose.orientation.w = 1.0
                if kind == Marker.SPHERE:
                    mk.scale.x = mk.scale.y = mk.scale.z = 0.3
                    mk.color.r, mk.color.g, mk.color.b, mk.color.a = 1.0, 0.1, 0.1, 0.8
                else:
                    mk.scale.z = 0.15
                    mk.color.r = mk.color.g = mk.color.b = mk.color.a = 1.0
                    mk.text = f"VICTIM {tr['id']}  {tr['t_max'] - 273.15:.1f}C  conf {tr['alert']['confidence']}"
                ma.markers.append(mk)
        self.marker_pub.publish(ma)


def main():
    rclpy.init()
    n = VictimDetector()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
