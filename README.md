# snake_rescue_sim

A ROS 2 and Gazebo-based search-and-rescue simulation featuring a custom-designed, modular snake robot. The robot is deployed in a simulated earthquake-damaged environment to explore confined spaces, navigate obstacles, and test victim-detection workflows

* **Target:** ROS 2 Lyrical + Gazebo Sim 10.4 on Ubuntu 26.04..
* **Robot:** a head and 12 modules with 12 yaw servos (DS6225MG model: 2.45 N·m, 6.5 rad/s) and 28 free-spinning wheels on 14 sticks, the same as the original robot.

![robot](docs/robot_preview.png)
![world](docs/world_preview.png)

---

## 1. Install & build

```bash
# ROS 2 Jazzy + Gazebo Harmonic (ros_gz) already installed
sudo apt install ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-robot-state-publisher \
                 ros-jazzy-teleop-twist-keyboard ros-jazzy-slam-toolbox ros-jazzy-rviz2
mkdir -p ~/snake_ws/src && cp -r snake_rescue_sim ~/snake_ws/src/
cd ~/snake_ws && colcon build --symlink-install && source install/setup.bash
```

## 2. Run

```bash
ros2 launch snake_rescue_sim sim.launch.py                 # Gazebo GUI + RViz
ros2 launch snake_rescue_sim sim.launch.py explore:=true   # autonomous free-space exploration
ros2 launch snake_rescue_sim sim.launch.py slam:=true      # + slam_toolbox map from the lidar
ros2 launch snake_rescue_sim sim.launch.py gui:=false      # headless server (sensors still render)
```

Drive it from a second terminal:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard       # i = forward, j/l = turn, k = stop
ros2 topic pub --once /snake/gait_mode std_msgs/String "data: scan"   # undulation|concertina|scan|straight|hold
ros2 topic echo /snake/victim_alert                        # confirmed victims (JSON)
ros2 topic echo /snake/hazard_alert                        # hot surfaces, gas, tip-over
```

A victim report is written to `~/snake_victim_report.json` each time a victim is confirmed.

---

## 3. How the robot was built from your STLs

The meshes are in millimetres; the URDF scales them by 0.001. These values were measured directly from the geometry:

| Feature | From the mesh | Used as |
|---|---|---|
| Joint axis | 8 mm extrusion at (10, 10) and Ø12 bearing hole at (10, 95), both vertical | yaw joint, **85 mm** module pitch |
| Head piece | bearing hole at (10, 87) | first joint 87 mm behind the head origin |
| Wheel sticks | Ø3 mm cross hole at y = 58.3, z = −1.7 (head piece: y = −47.7 and 50.3) | 14 axles × 2 wheels |
| Wheel | OD 7.8 mm | passive continuous joint, rubber μ = 1.0 |
| `head_piece` = `head_piece1` | identical files (same MD5) | used once |
| `head_fixation1` | already in the head-piece frame | mounted on the head |

Module order: head, then 4 main pieces, 3 battery pieces, and 5 main pieces (the last one acts as the tail). Wheels roll forward easily but grip sideways, which gives the "snake scale" effect the original LEGO wheels provide.

**Assumptions you may want to change** (all at the top of `urdf/flipper_snake.urdf.xacro`):

* **`head_shell_z`:** aligned to its pocket, the internal pocket of `Snake_Head.stl` would put the shell's belly about 26 mm *below* the wheels. The shell is lifted so it clears the floor. The shell was also decimated from 204k to 40k triangles for rendering.
* **Masses:** 0.11 kg per module (printed piece, servo and bearing), 0.14 kg per battery module, 0.32 kg for the head. The total is about 1.8 kg; replace these with weighed values.
* **Joint limit:** ±1.2 rad. The repo gives the servo range, but not the angle at which the pieces collide.
* **Collisions:** simple boxes per module plus wheel cylinders. These are fast and stable; the STLs are used for visuals only.

## 4. Sensor suite (why each one is there)

| Sensor | Where | Gazebo model | Rescue purpose | ROS topic |
|---|---|---|---|---|
| RGB camera 640×480, 69° | nose pod | `camera` | visual check and tele-operation | `/snake/camera/image` |
| Depth (ToF) 320×240, 0.05–4 m | nose pod | `depth_camera` | 3-D shape of voids; range to detections | `/snake/depth/image`, `/snake/depth/points` |
| **Thermal LWIR** 160×120 (Lepton-like) | nose pod | `thermal` + `Thermal` system on objects | **body-heat detection** through dust and in darkness | `/snake/thermal/image` (mono16, K×100), `/snake/thermal/overlay` |
| 2-D LiDAR, 360°, 12 m | top of head | `gpu_lidar` | mapping the collapsed structure (SLAM) | `/snake/scan` |
| Ultrasonic ×3 (HC-SR04 cone) | nose, left, right | `gpu_lidar` ray fan → `Range` | frontal and side **proximity**; drives the stop/steer reflex | `/snake/range/us_*` |
| IR ToF ×9 (VL53L0X) | sides of modules 3, 6, 9, 12, and the tail | 1-ray `gpu_lidar` → `Range` | body-side clearance in tight gaps; backing out | `/snake/range/tof_*` |
| IMU ×2 | head, module 6 | `imu` | tip-over and impact detection, posture | `/snake/imu/head`, `/snake/imu/mid` |
| CO₂ (NDIR) | head | **synthetic** node | exhaled breath of a buried victim | `/snake/co2_ppm` |
| Gas CH₄ | head | **synthetic** node | broken gas line (explosion risk for rescuers) | `/snake/gas_ppm` |
| Microphone | head | **synthetic** node | tapping or calling | `/snake/audio_db` |
| Battery 2S 2200 mAh | — | `LinearBatteryPlugin` | mission endurance | `/snake/battery` |
| Joint states / odometry | — | Gazebo systems | TF, path; odometry is **ground truth** | `/joint_states`, `/snake/odom`, `/tf` |

Gazebo has no CO₂, gas or microphone sensor. `env_sensor_sim` generates plausible readings from the distance between the head and the victim or leak positions in `config/victims.yaml`. Walls do not block these readings. Treat them as test signals for the fusion logic, not physics.

## 5. Software

| Node | Role |
|---|---|
| `gait_controller` | `/cmd_vel` → serpenoid lateral undulation (wave head→tail, smaller swing near the head for a steadier camera), concertina, head **scan**, straight, hold. Slows and steers away from obstacles using the ultrasonics, stops on tip-over, and pauses with a head scan when a victim is confirmed. `explore:=true` steers toward the widest lidar gap and reverses if it is stuck. |
| `proximity_node` | ray fans → `sensor_msgs/Range` (closest echo in the cone), `/snake/proximity_min` |
| `victim_detector` | thermal blobs in the skin band 305.5–315 K → range from the depth image (lidar fallback) → position in `odom` → tracked; confirmed after 3 hits. Confidence = 0.6 thermal + 0.25 CO₂ + 0.15 audio. Anything above 320 K raises a **hot-surface hazard**, not a victim. Publishes RViz markers and a false-colour overlay. |
| `env_sensor_sim` | synthetic CO₂, gas and audio (see above) |

Pure logic (gaits, reflex, thermal blobs) lives in `gaits.py` and `thermal.py` and is unit-tested: `python3 -m pytest test/`.

## 6. The world (`worlds/earthquake_rubble.sdf`)

The world is a two-room collapsed building in front of a street. The snake spawns at the origin facing the building. It contains:

* leaning and broken walls, and a **pancaked slab** that forms a wedge void (victim 1 is inside it)
* a fallen column pinning a **partly buried victim** (victim 2; only the head and an arm are exposed)
* a **0.26 m wall breach** that the snake fits through and a person does not, leading to room B
* an A-frame crawl tunnel, and **victim 3** behind the breach
* about 70 concrete or brick chunks, rebar, overturned furniture, and light cardboard the snake can push
* **thermal decoys**: a broken hot-water pipe (338 K) and a smouldering cable (420 K); and a broken gas line
* dim, dusty lighting

The world is generated by `tools/generate_world.py --seed N`, which also writes `config/victims.yaml`. Change the seed or edit the script to make new scenarios. Edit the generator, not the SDF.

## 7. Tuning tips

* **The snake turns the wrong way on `j`/`l`:** set `turn_sign: 1.0` in `config/gait.yaml`.
* **It moves too slowly or slips:** raise `amplitude` (0.5–0.8) or lower `waves` (1.0). Forward speed scales with the gait frequency.
* **Servo stiffness:** `p_gain` in `urdf/snake_control.gazebo.xacro`.
* **Jittery wheels:** raise the wheel inertia, or increase `max_step_size` slightly. Wheels this small are the most solver-sensitive part.
* **The point cloud looks rotated in RViz:** change the depth camera's `gz_frame_id` to `depth_camera_link`. Gazebo versions differ in whether points come out in the optical frame.

## 8. Validation, Known Limits & Next Steps

### Simulation validation

The simulation has been successfully launched and run in Gazebo. The robot model and simulation environment have been tested in a live simulation, with iterative tuning performed based on observed behaviour.

The project has been developed and tested using ROS 2 Lyrical and Gazebo Sim 10.4 on Ubuntu 26.04.

### Known limitations

- Planar motion only. The current robot uses yaw joints and cannot lift its body over large obstacles.
- Odometry is currently ground truth. A more realistic implementation would use IMU and joint-based odometry or SLAM-based localisation.
- Synthetic CO₂, gas and audio readings are approximations for testing the victim-detection pipeline, not physically simulated sensor measurements.

### Future improvements

- Improve locomotion over uneven rubble.
- Integrate more realistic localisation and odometry.
- Improve sensor fusion and victim detection.
- Validate performance across different rubble configurations and simulation scenarios.
