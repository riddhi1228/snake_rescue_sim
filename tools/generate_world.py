#!/usr/bin/env python3
"""Generate the collapsed-building world (worlds/earthquake_rubble.sdf) and victims config.

Usage:  python3 generate_world.py [--seed 7] [--out ../worlds/earthquake_rubble.sdf]

Layout (robot spawns at the origin facing +x):
  x 0..1.3   open approach (street / entry)
  x 1.3..7   collapsed two-room building: leaning walls, pancaked slab forming a wedge void,
             fallen column, A-frame crawl tunnel, narrow wall breach (0.26 m), debris field,
             rebar, overturned furniture.
  3 victims (thermal 304-310 K), 2 hot distractors (broken hot-water pipe 338 K, smouldering
  cable 420 K) and a gas-leak point.  Victim / hazard positions are written to
  config/victims.yaml for the simulated CO2 / gas / audio sensors.
"""
import argparse, math, os, random

HERE = os.path.dirname(os.path.abspath(__file__))
CONCRETE = "0.55 0.53 0.50 1"
CONCRETE_DARK = "0.38 0.37 0.35 1"
BRICK = "0.55 0.27 0.18 1"
WOOD = "0.45 0.30 0.16 1"
RUST = "0.35 0.18 0.10 1"


def mat(rgba, rough=0.95):
    return (f"<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse>"
            f"<specular>0.05 0.05 0.05 1</specular>"
            f"<pbr><metal><roughness>{rough}</roughness><metalness>0</metalness></metal></pbr></material>")


def thermal(t):
    return (f'<plugin filename="gz-sim-thermal-system" name="gz::sim::systems::Thermal">'
            f"<temperature>{t:.2f}</temperature></plugin>")


def geom(shape, size):
    if shape == "box":
        return f"<box><size>{size[0]:.4f} {size[1]:.4f} {size[2]:.4f}</size></box>"
    if shape == "cyl":
        return f"<cylinder><radius>{size[0]:.4f}</radius><length>{size[1]:.4f}</length></cylinder>"
    if shape == "cap":
        return f"<capsule><radius>{size[0]:.4f}</radius><length>{size[1]:.4f}</length></capsule>"
    if shape == "sph":
        return f"<sphere><radius>{size[0]:.4f}</radius></sphere>"
    raise ValueError(shape)


def part(name, shape, size, pose, rgba, temp=None, collide=True, mu=0.9):
    p = " ".join(f"{v:.4f}" for v in pose)
    g = geom(shape, size)
    s = (f'<visual name="{name}_v"><pose>{p}</pose><geometry>{g}</geometry>{mat(rgba)}'
         f'{thermal(temp) if temp else ""}</visual>')
    if collide:
        s += (f'<collision name="{name}_c"><pose>{p}</pose><geometry>{g}</geometry>'
              f"<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>")
    return s


def static_model(name, parts, pose=(0, 0, 0, 0, 0, 0)):
    p = " ".join(f"{v:.4f}" for v in pose)
    return (f'<model name="{name}"><static>true</static><pose>{p}</pose>'
            f'<link name="link">{"".join(parts)}</link></model>\n')


def dynamic_box(name, size, pose, mass, rgba):
    p = " ".join(f"{v:.4f}" for v in pose)
    x, y, z = size
    i = lambda a, b: mass * (a * a + b * b) / 12
    return (f'<model name="{name}"><pose>{p}</pose><link name="link">'
            f"<inertial><mass>{mass}</mass><inertia><ixx>{i(y,z):.6f}</ixx><iyy>{i(x,z):.6f}</iyy>"
            f"<izz>{i(x,y):.6f}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>"
            f'{part("b", "box", size, (0,0,0,0,0,0), rgba, mu=0.6)}</link></model>\n')


def victim(name, x, y, yaw, buried=False):
    """Lying human, ~1.75 m. Skin 309.5 K, clothing 304 K (as seen by LWIR)."""
    skin, cloth, pants = "0.80 0.62 0.50 1", "0.30 0.35 0.45 1", "0.22 0.22 0.25 1"
    parts = [
        part("head", "sph", (0.10,), (0.78, 0, 0.10, 0, 0, 0), skin, 309.5),
        part("torso", "box", (0.55, 0.36, 0.20), (0.40, 0, 0.11, 0, 0, 0), cloth, 304.0),
        part("leg_l", "cap", (0.075, 0.70), (-0.25, 0.10, 0.08, 0, 1.5708, 0.05), pants, 303.0),
        part("leg_r", "cap", (0.075, 0.70), (-0.25, -0.10, 0.08, 0, 1.5708, -0.08), pants, 303.0),
        part("arm_l", "cap", (0.05, 0.50), (0.42, 0.27, 0.06, 0, 1.5708, 0.35), skin, 308.5),
        part("arm_r", "cap", (0.05, 0.50), (0.62, -0.30, 0.06, 0, 1.5708, -0.9), skin, 308.5),
    ]
    if buried:  # concrete chunks covering legs and torso; head + right arm exposed
        parts += [part("cover1", "box", (0.70, 0.55, 0.16), (-0.15, 0, 0.24, 0.12, 0, 0.1), CONCRETE_DARK),
                  part("cover2", "box", (0.45, 0.60, 0.14), (0.38, 0.05, 0.30, -0.2, 0.05, -0.2), CONCRETE)]
    return static_model(name, parts, (x, y, 0, 0, 0, yaw))


def wall(name, cx, cy, length, h, yaw, lean=0.0, thick=0.2, rgba=BRICK):
    # leaning walls pivot about their base edge
    z = h / 2 * math.cos(lean)
    off = h / 2 * math.sin(lean)
    px, py = cx + off * math.sin(yaw), cy - off * math.cos(yaw)
    return static_model(name, [part("w", "box", (length, thick, h), (0, 0, 0, lean, 0, 0), rgba)],
                        (px, py, z, 0, 0, yaw))


def build(seed):
    rnd = random.Random(seed)
    m = []
    # ---- outer walls (broken) ----
    m.append(wall("wall_south_a", 2.6, -2.6, 2.6, 1.6, 0.0))
    m.append(wall("wall_south_b", 5.6, -2.7, 2.2, 0.9, 0.0, lean=-0.35))
    m.append(wall("wall_north_a", 3.2, 2.6, 3.6, 2.2, 0.0))
    m.append(wall("wall_north_b", 6.2, 2.5, 1.6, 1.1, 0.0, lean=0.5))
    m.append(wall("wall_east", 7.1, 0.0, 5.0, 1.8, 1.5708))
    # front facade: collapsed, with a doorway-sized gap and a low breach
    m.append(wall("facade_a", 1.3, -1.6, 2.0, 1.4, 1.5708))
    m.append(wall("facade_b", 1.3, 1.9, 1.4, 0.7, 1.5708, lean=0.25))
    # interior wall between room A and B with a 0.26 m breach (snake-sized, not human-sized)
    m.append(wall("inner_a", 4.6, -1.35, 2.5, 2.0, 1.5708, thick=0.15, rgba=CONCRETE))
    m.append(wall("inner_b", 4.6, 1.41, 2.5, 2.0, 1.5708, thick=0.15, rgba=CONCRETE))

    # ---- pancaked slab forming a wedge void (victim_1 inside) ----
    m.append(static_model("pancake_slab", [
        part("slab", "box", (2.4, 1.7, 0.12), (0, 0, 0, 0, -0.17, 0), CONCRETE),
        part("rebar1", "cyl", (0.006, 0.6), (1.25, 0.4, 0.12, 0, 1.2, 0.2), RUST, collide=False),
        part("rebar2", "cyl", (0.006, 0.5), (1.22, -0.3, 0.15, 0.4, 1.1, 0), RUST, collide=False),
    ], (3.0, -0.9, 0.27, 0, 0, 0)))
    m.append(static_model("slab_support_pile", [
        part("c1", "box", (0.4, 0.5, 0.40), (0, 0, 0.20, 0, 0, 0.3), CONCRETE_DARK),
        part("c2", "box", (0.3, 0.3, 0.25), (0.1, 0.5, 0.125, 0, 0, -0.4), CONCRETE),
    ], (4.1, -0.9, 0, 0, 0, 0)))

    # ---- fallen column + stub ----
    m.append(static_model("fallen_column", [part("col", "cyl", (0.16, 2.2), (0, 0, 0, 0, 1.5708, 0), CONCRETE)],
                          (2.9, 1.25, 0.16, 0, 0, 0.35)))
    m.append(static_model("column_stub", [part("stub", "cyl", (0.16, 0.6), (0, 0, 0.3, 0, 0, 0), CONCRETE)],
                          (2.0, 1.9, 0, 0, 0, 0)))

    # ---- A-frame crawl tunnel in room B (0.3 m high) ----
    m.append(static_model("aframe_tunnel", [
        part("left", "box", (1.6, 0.36, 0.06), (0, 0.15, 0.15, -1.0, 0, 0), CONCRETE),
        part("right", "box", (1.6, 0.36, 0.06), (0, -0.15, 0.15, 1.0, 0, 0), CONCRETE),
    ], (5.9, 0.6, 0, 0, 0, 0.1)))

    # ---- overturned furniture ----
    m.append(static_model("table_overturned", [
        part("top", "box", (1.2, 0.7, 0.03), (0, 0, 0.36, 1.5708, 0, 0), WOOD),
        part("leg1", "cyl", (0.02, 0.7), (0.55, 0.36, 0.38, 1.5708, 0, 0), WOOD),
        part("leg2", "cyl", (0.02, 0.7), (-0.55, 0.36, 0.38, 1.5708, 0, 0), WOOD),
    ], (5.5, -1.8, 0, 0, 0, 0.2)))
    m.append(static_model("bookshelf_fallen", [part("shelf", "box", (1.8, 0.35, 0.4), (0, 0, 0.2, 0, 0, 0), WOOD)],
                          (6.3, -0.6, 0, 0, 0, 1.3)))

    # ---- victims ----
    victims = [("victim_1", 3.25, -0.95, 0.2, False),   # in the wedge void under the slab
               ("victim_2", 2.3, 0.75, -1.0, True),     # partially buried, head/arm exposed
               ("victim_3", 6.0, 1.75, 2.8, False)]     # room B, behind the narrow breach
    for v in victims:
        m.append(victim(*v))

    # ---- thermal distractors & hazards ----
    m.append(static_model("hot_water_pipe", [part("pipe", "cyl", (0.04, 1.4), (0, 0, 0.04, 0, 1.5708, 0),
                                                  "0.6 0.6 0.62 1", 338.0)], (5.4, 0.2, 0, 0, 0, 1.2)))
    m.append(static_model("smouldering_cable", [part("cable", "cap", (0.02, 0.5), (0, 0, 0.02, 0, 1.5708, 0),
                                                     "0.1 0.08 0.08 1", 420.0)], (2.2, -1.9, 0, 0, 0, 0.6)))
    m.append(static_model("gas_pipe_broken", [part("gp", "cyl", (0.03, 0.8), (0, 0, 0.03, 0, 1.5708, 0),
                                                   "0.85 0.75 0.1 1")], (6.6, 2.0, 0, 0, 0, 0.3)))

    # ---- random debris field (static concrete / brick chunks) ----
    keep_clear = [(0.0, 0.0, 1.0), (3.25, -0.95, 0.9), (2.3, 0.75, 0.9), (1.5, 0.3, 0.5), (2.0, 0.3, 0.4),
                  (3.8, 0.2, 0.4), (4.2, 0.1, 0.3), (6.0, 1.75, 0.9),
                  (4.6, 0.0, 0.35), (5.9, 0.6, 0.7)]   # spawn, victims, breach, tunnel mouth
    placed = 0
    while placed < 70:
        x, y = rnd.uniform(1.5, 7.0), rnd.uniform(-2.5, 2.4)
        if any(math.hypot(x - a, y - b) < r for a, b, r in keep_clear):
            continue
        sx, sy, sz = rnd.uniform(0.08, 0.35), rnd.uniform(0.08, 0.3), rnd.uniform(0.05, 0.22)
        rgba = rnd.choice([CONCRETE, CONCRETE_DARK, BRICK])
        rp = (rnd.uniform(-0.25, 0.25), rnd.uniform(-0.25, 0.25), rnd.uniform(0, 6.28))
        m.append(static_model(f"debris_{placed}", [part("d", "box", (sx, sy, sz), (0, 0, 0, *rp), rgba)],
                              (x, y, sz * 0.4, 0, 0, 0)))
        placed += 1
    # loose rebar sticking out
    for i in range(10):
        x, y = rnd.uniform(1.6, 6.8), rnd.uniform(-2.4, 2.3)
        if any(math.hypot(x - a, y - b) < r for a, b, r in keep_clear):
            continue
        m.append(static_model(f"rebar_{i}", [part("r", "cyl", (0.007, rnd.uniform(0.5, 1.1)),
                                                  (0, 0, 0, rnd.uniform(-1.2, 1.2), rnd.uniform(0.6, 1.4), 0), RUST)],
                              (x, y, 0.1, 0, 0, rnd.uniform(0, 6.28))))
    # light movable debris the snake can shove (cardboard / plastic)
    for i in range(5):
        x, y = rnd.uniform(0.6, 1.2), rnd.uniform(-1.2, 1.2)
        m.append(dynamic_box(f"cardboard_{i}", (0.12, 0.09, 0.07), (x, y, 0.035, 0, 0, rnd.uniform(0, 3)),
                             0.08, "0.65 0.5 0.3 1"))

    hazards = {"gas_leak": [6.6, 2.0], "hot_pipe": [5.4, 0.2], "smouldering_cable": [2.2, -1.9]}
    return "".join(m), victims, hazards


WORLD_HEAD = """<?xml version="1.0"?>
<!-- GENERATED by tools/generate_world.py (seed {seed}) - edit the generator, not this file -->
<sdf version="1.10">
  <world name="earthquake_rubble">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <!-- ambient temperature seen by the thermal camera for objects without a Thermal system -->
    <atmosphere type="adiabatic">
      <temperature>295.0</temperature>
      <temperature_gradient>0.0</temperature_gradient>
    </atmosphere>
    <gravity>0 0 -9.81</gravity>

    <scene>
      <ambient>0.35 0.33 0.30 1</ambient>
      <background>0.62 0.58 0.52 1</background>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>

    <!-- hazy late-afternoon sun + work lights from the rescue team -->
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.75 0.70 0.62 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.3 -0.8</direction>
    </light>
    <light type="point" name="work_light_room_a">
      <pose>3.0 0.0 1.8 0 0 0</pose>
      <diffuse>0.6 0.55 0.45 1</diffuse>
      <attenuation><range>6</range><constant>0.4</constant><linear>0.1</linear><quadratic>0.02</quadratic></attenuation>
      <cast_shadows>false</cast_shadows>
    </light>
    <light type="point" name="dim_light_room_b">
      <pose>6.0 0.5 1.5 0 0 0</pose>
      <diffuse>0.25 0.23 0.2 1</diffuse>
      <attenuation><range>4</range><constant>0.6</constant><linear>0.2</linear><quadratic>0.05</quadratic></attenuation>
      <cast_shadows>false</cast_shadows>
    </light>

    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="c">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface>
        </collision>
        <visual name="v">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material><ambient>0.48 0.46 0.43 1</ambient><diffuse>0.48 0.46 0.43 1</diffuse>
            <specular>0.02 0.02 0.02 1</specular></material>
        </visual>
      </link>
    </model>
"""
WORLD_TAIL = """  </world>
</sdf>
"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--out", default=os.path.join(HERE, "..", "worlds", "earthquake_rubble.sdf"))
    ap.add_argument("--victims-out", default=os.path.join(HERE, "..", "config", "victims.yaml"))
    a = ap.parse_args()
    body, victims, hazards = build(a.seed)
    with open(a.out, "w") as f:
        f.write(WORLD_HEAD.format(seed=a.seed) + body + WORLD_TAIL)
    with open(a.victims_out, "w") as f:
        f.write("# GENERATED by tools/generate_world.py - ground truth used ONLY by env_sensor_sim\n")
        f.write("# (synthetic CO2 / audio / gas fields) and for scoring; detectors never read it.\n")
        f.write("env_sensor_sim:\n  ros__parameters:\n")
        f.write("    victim_xy: [" + ", ".join(f"{v[1]:.2f}, {v[2]:.2f}" for v in victims) + "]\n")
        f.write(f"    gas_leak_xy: [{hazards['gas_leak'][0]:.2f}, {hazards['gas_leak'][1]:.2f}]\n")
    print("wrote", os.path.normpath(a.out), "and", os.path.normpath(a.victims_out))


if __name__ == "__main__":
    main()
