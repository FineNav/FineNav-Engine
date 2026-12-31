# FineNav Simulator

`finenav_simulator` provides a Gazebo-based simulation environment for
FineNav. It includes:

- Gazebo worlds and terrain models for simulation and visualization.
- A xacro-defined four-wheel robot with LiDAR and IMU sensors.
- ROS 2 and Gazebo transport bridging.
- Ground-truth odometry, `odom -> base_link` TF, and trajectory publishing.
- An optional RViz2 configuration for inspecting the robot, TF, path, and LiDAR
  point cloud.

The simulation uses Gazebo ground-truth odometry as its localization source.
By default, the `map -> odom` transform is therefore published as an identity
transform.

[Requirements](#requirements) • [Build](#build) • [Run](#run) • [Topics](#topics) • [Configuration](#configuration-files) • [Troubleshooting](#troubleshooting)

## Requirements

- ROS 2 Humble
- Ignition Gazebo 6 (tested with 6.18)
- `ros_gz_sim` and `ros_gz_bridge`
- ROS 2 packages: `robot_state_publisher`, `rviz2`
- Build tool: `xacro`
- Ignition Rendering Ogre1 plugin (`libignition-rendering6-ogre1`)

The launch configuration uses the Ignition Gazebo 6 interface. It is not
intended for Gazebo Classic.

## Build

Build the package from the workspace root. If `rosdep` has not been initialized
on this machine, run `sudo rosdep init` and `rosdep update` once before
continuing. The commands below assume the checkout is at
`~/finenav_ws/src/FineNav-Engine`.

```bash
cd ~/finenav_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/FineNav-Engine --ignore-src --rosdistro humble -y
colcon build --packages-select finenav_simulator
source install/setup.bash
```

The package dependencies are declared in [`package.xml`](package.xml). The
installed environment hooks add the shipped terrain models and generated robot
model to `GZ_SIM_RESOURCE_PATH`, allowing Gazebo to resolve `model://` URIs.
Source `/opt/ros/humble/setup.bash` and `install/setup.bash` whenever a new
terminal is opened.

## Run

From a terminal that has sourced both setup files, start the default
simulation:

```bash
ros2 launch finenav_simulator finenav_simulator.launch.py
```

[`finenav_simulator.launch.py`](launch/finenav_simulator.launch.py) declares these launch arguments and defaults:

| Argument | Description | Current default |
| --- | --- | --- |
| `use_sim_time` | Use Gazebo's simulation clock | `true` |
| `world_name` | World file under `resource/worlds` | `flat_small_scale_maze.world` |
| `enable_rviz` | Start RViz2 with `rviz/finenav.rviz` | `true` |

All arguments can be overridden from the command line:

```bash
ros2 launch finenav_simulator finenav_simulator.launch.py \
  world_name:=map_desert.world \
  enable_rviz:=false
```

> [!IMPORTANT]
> Gazebo starts paused by default. Click **Play** in the Gazebo GUI before
> expecting physics, odometry, or LiDAR data to update.

### Verify the simulation

After pressing **Play**, check the main streams in separate terminals:

```bash
ros2 topic hz /odom
ros2 topic hz /lidar
ros2 run tf2_ros tf2_echo odom base_link
```

`/odom` is published at 50 Hz by the robot model and `/lidar` at 10 Hz; the
observed rates still depend on rendering and machine performance.

## Available Worlds

| World | Geometry | Notes |
| --- | --- | --- |
| `flat_small_scale_maze.world` | Flat ground plane and box walls | Simplest world for basic navigation and control tests |
| `map_desert.world` | DAE height-map terrain | Robot spawn height must match the local surface |
| `map_hill.world` | Large DAE hill terrain | Uneven terrain; verify the spawn pose before use |
| `map_vocano.world` | DAE terrain | Uneven terrain with a robot placement away from the origin |

> [!WARNING]
> Each world embeds a `fine_robot` instance. When adding or modifying a terrain
> world, verify that the robot spawn pose matches the local surface.

## Runtime Structure

`finenav_simulator.launch.py` starts `gazebo_world.launch.py` and optionally
RViz2 after three seconds. `gazebo_world.launch.py` starts Ignition Gazebo with
the selected world and `robot.launch.py`, which launches `parameter_bridge`,
`robot_state_publisher`, and `sim_publishers_node`.

`sim_publishers_node` publishes the static identity `map -> odom`, the dynamic
`odom -> base_link` and `/path`, and static aliases for Gazebo's scoped sensor
frames. All topics are absolute and are not namespaced; run one simulation per
ROS 2 domain.

## Topics

The main bridged topics are `/clock`, `/lidar` (`PointCloud2`), `/imu`,
`/joint_states`, `/odom` (`Odometry`), `/cmd_vel` (`Twist`, ROS to Gazebo), and
`/path` (`Path`, derived from `/odom`). The full mapping is in
[`config/sim_ros_gz_bridge.yaml`](config/sim_ros_gz_bridge.yaml). No occupancy
grid or global map topic is published.

## TF Tree

- `map -> odom`: static identity while `enable_identity_map_to_odom` is enabled;
  otherwise another localization component must provide it.
- `odom -> base_link`: generated from the ground-truth `/odom` pose.
- `base_link`: `robot_state_publisher` connects the robot links, while static
  aliases connect the logical sensor frames to Gazebo's scoped sensor frames.

## Robot Model and Sensors

The robot source is
[`resource/robot/model.sdf.xacro`](resource/robot/model.sdf.xacro). CMake
generates `models/fine_robot/model.sdf` from this template during the build.
Gazebo loads the installed SDF, and the launch file converts the same SDF to
URDF for `robot_state_publisher`. Rebuild `finenav_simulator` after editing the
xacro template, even when using `--symlink-install`, then restart the
simulation so Gazebo and `robot_state_publisher` load the new model.

- `base_link` is located at the ground projection of the wheel rotation center.
- Four wheels have radius `0.15 m`; the wheel centers are placed at `z=0.15 m`.
- The LiDAR provides a 360-degree horizontal scan, a `-0.785` to `0.785 rad`
  vertical scan, a `0.08 to 7.0 m` range, and a `10 Hz` update rate.
- The IMU updates at `200 Hz`.
- Gazebo publishes ground-truth odometry at `50 Hz`.

When changing the robot dimensions, update the xacro properties and verify
against the `<model name="fine_robot"><pose>` entry in every world file.

## Configuration Files

| File | Purpose |
| --- | --- |
| `config/sim_ros_gz_bridge.yaml` | ROS/Gazebo topic bridge configuration |
| `resource/ign/gui.config` | Gazebo GUI layout and Ogre1 engine selection |
| `config/sim_config.yaml` | ROS parameters for `sim_publishers_node` |

The [`sim_config.yaml`](config/sim_config.yaml) parameters are:

| Parameter | Current value | Purpose |
| --- | --- | --- |
| `enable_identity_map_to_odom` | `true` | Publish the static identity `map -> odom` transform |
| `map_frame` | `map` | Parent frame of the static transform |
| `odom_frame` | `odom` | Child frame of the static transform |
| `input_odom_topic` | `/odom` | Odometry input used for the dynamic TF and trajectory |
| `path_topic` | `/path` | Published trajectory topic |
| `max_path_points` | `2000` | Maximum trajectory poses; the oldest poses are removed first, and nonpositive values are unbounded |
| `publish_tf` | `true` | Publish the dynamic odometry TF; does not affect `map -> odom` |

To disable the static identity transform, set
`enable_identity_map_to_odom` to `false` in
[`config/sim_config.yaml`](config/sim_config.yaml) and relaunch the simulation.
With a non-symlink install, rebuild `finenav_simulator` first so the updated
configuration file is installed.

## Teleoperation

Gazebo must be running (click **Play**) before teleoperation has an effect. The
Gazebo side panel provides a native **Teleop** plugin with Button, Keyboard,
and Sliders tabs. The robot accepts standard `geometry_msgs/msg/Twist`
commands on `/cmd_vel`.

## Rendering Notes

The package uses Ogre1 for both Gazebo rendering contexts:

- The GUI selects Ogre1 through `<engine>ogre</engine>` in
  `resource/ign/gui.config`.
- The Gazebo server adds `--render-engine-server ogre` so the GPU LiDAR sensor
  uses the same rendering engine.

This avoids Ogre2 material and COLLADA tangent failures observed with the DAE
terrain maps in Ignition Gazebo 6 on VMware SVGA3D.

Ogre1's GPU ray implementation limits the internal camera vertical field of
view to `2.8 rad`. The LiDAR's vertical range is therefore kept symmetric at
`-0.785` to `0.785 rad` (`±45°`). Expanding the range beyond this value can
cause Gazebo to exit during sensor initialization. These limits are defined by
`lidar_vertical_min_angle` and `lidar_vertical_max_angle` in
`resource/robot/model.sdf.xacro`.

The RViz configuration displays the robot, TF, path, and `/lidar` point cloud,
but it does not display the Gazebo terrain mesh. Its grid is fixed at `z=0` in
`odom`. On an elevated terrain map, the robot can therefore appear above the
grid even when it is correctly standing on the ground in Gazebo; this is not a
TF error.

## Troubleshooting

| Symptom | Likely cause | Check / action |
| --- | --- | --- |
| Gazebo exits immediately | Invalid `world_name` or rendering initialization failure | Confirm the file exists under `resource/worlds`; inspect the latest server log |
| Gazebo opens but the robot does not move | Simulation is paused | Click **Play** |
| Gazebo exits with a vertical FOV error | LiDAR FOV exceeds the Ogre1 camera limit | Keep `lidar_vertical_min_angle` / `lidar_vertical_max_angle` within `±0.785 rad` |
| RViz shows the robot but no point cloud | Simulation is paused or sensor rendering failed | Run the simulation, then check `ros2 topic hz /lidar` and the server log |
| RViz shows no terrain | `rviz/finenav.rviz` has no Map or Marker display | Expected with the current configuration |
| Robot appears above the RViz grid | The world uses non-zero terrain elevation while the grid is at `z=0` | Compare against the Gazebo scene; this is usually expected |
| Robot floats in Gazebo | The world's spawn pose does not match the local terrain height | Verify `<model name="fine_robot"><pose>` in the corresponding world file |

Runtime logs are written under:

```text
~/.ignition/gazebo/log/
~/.ignition/rendering/
~/.ros/log/
```

## Package Layout

```text
finenav_simulator/
├── CMakeLists.txt
├── package.xml
├── config/
│   ├── sim_config.yaml
│   └── sim_ros_gz_bridge.yaml
├── hooks/
├── include/finenav_simulator/
├── launch/
│   ├── finenav_simulator.launch.py
│   └── simulation/
│       ├── gazebo_world.launch.py
│       └── components/
│           ├── gazebo.launch.py
│           └── robot.launch.py
├── models/
│   └── fine_robot/model.config
├── resource/
│   ├── ign/gui.config
│   ├── model/
│   ├── robot/model.sdf.xacro
│   └── worlds/
├── rviz/finenav.rviz
├── scripts/
└── src/
```
