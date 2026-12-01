# unity-ros2-nav2-llm

A TurtleBot3 simulated in Unity, driven by ROS 2 Nav2, and (next) commanded in natural language through an
LLM agent, with a measured success rate.

**Status: work in progress.** The robot maps the apartment on its own and drives to goals set in rviz2.
The LLM agent and the evaluation table are next.

## What works today

- TurtleBot3 Waffle imported from URDF into Unity 6.3 LTS, driven by physics (wheel joints, not teleporting).
- Unity publishes what a real robot would: a 2D lidar (`/scan`), wheel odometry (`/odom`, `/tf`) and wheel
  joint states. It subscribes to velocity commands (`/cmd_vel`).
- A map of the Unity room built with SLAM Toolbox, then Nav2 (AMCL, planner, MPPI controller) drives the robot
  to goals clicked in rviz2.

```
            Unity 6.3 (Windows)                          ROS 2 Lyrical (Ubuntu 26.04 in WSL2)
 +-------------------------------------+         +------------------------------------------+
 | TurtleBot3 (URDF, ArticulationBody)  |         |  ros_tcp_endpoint                         |
 |  DiffDriveController   <- /cmd_vel   | <-TCP-> |  robot_state_publisher (URDF frames)      |
 |  LaserScanSensor       -> /scan      |  10000  |  Nav2: map_server, AMCL, planner,         |
 |  WheelOdometryPublisher-> /odom, /tf |         |        controller, velocity smoother       |
 |                        -> /joint_states        |  rviz2                                    |
 +-------------------------------------+         +------------------------------------------+
```

The test apartment (8 x 6 m: kitchen, living room, bedroom, hallway; the robot starts in the hallway):

![Apartment](docs/apartment_angle.png)

## Stack

| Part | Version |
|---|---|
| Unity | 6000.3.29f1 (6.3 LTS), URP |
| ROS-TCP-Connector / URDF-Importer | v0.7.1 / v0.5.2 |
| ROS 2 | Lyrical Luth, Ubuntu 26.04 in WSL2 |
| Nav2 | 1.5.2 |

## Layout

The repo root is the Unity project.

```
Assets/Scenes/Room.unity       the test apartment (built by SimLab > Build Apartment)
Assets/Scripts/                drive, lidar, odometry, ROS clock
Assets/Editor/                 SimLab > Import TurtleBot3 (import + fixes), SimLab > Build Apartment
Assets/ThirdParty/             Kenney Furniture Kit (CC0)
Assets/URDF/                   TurtleBot3 Waffle URDF and meshes (from nav2_minimal_tb3_sim)
ros2_ws/src/simlab_bringup/    launch files, rviz config, saved map, Nav2 params
docs/
```

## Run it

One-time setup in WSL (Ubuntu 26.04, ROS 2 Lyrical installed from debs):

```bash
sudo apt install ros-lyrical-navigation2 ros-lyrical-nav2-bringup ros-lyrical-nav2-minimal-tb3-sim
mkdir -p ~/simlab_ws/src && cd ~/simlab_ws/src
git clone -b main-ros2 https://github.com/Unity-Technologies/ROS-TCP-Endpoint.git
ln -s /mnt/c/<path to this repo>/ros2_ws/src/simlab_bringup simlab_bringup
cd ~/simlab_ws && colcon build
echo 'source ~/simlab_ws/install/setup.bash' >> ~/.bashrc
```

Then, in this order:

```bash
ros2 launch simlab_bringup sim_bridge.launch.py   # TCP bridge, robot_state_publisher, rviz2
# open the repo root in Unity 6.3, scene Assets/Scenes/Room.unity, press Play
ros2 launch simlab_bringup navigation.launch.py   # Nav2 on the saved map
```

In rviz2, use "2D Pose Estimate" to give AMCL the start pose, then "2D Goal Pose".

## Autonomous mapping

`ros2 launch simlab_bringup explore.launch.py` maps the apartment with no driver: SLAM Toolbox builds the
map, Nav2 drives, and `frontier_explorer` (own package in `ros2_ws/src`, written because `explore_lite` is
not available for ROS 2 Lyrical) keeps sending the robot to the edge of the known map, then saves it and
returns to the start. Unity draws the live map, frontiers, goal and planned path over the apartment.

![Autonomous mapping result](docs/explore_result.png)

Planner and footprint settings were compared on the same apartment:

| Setup | Time | Failed goals | Mapped | Back at start |
|---|---|---|---|---|
| Circle (0.22 m) + NavFn, inflation 0.70 m | 265 s | 3 / 27 | 31.9 m2 | yes |
| Real footprint + Smac Hybrid-A* | 270 s | 9 / 24 | ~29 m2 | yes |
| Real footprint + Smac State Lattice | 225 s | 5 / 21 | 31.4 m2 | yes |
| State Lattice, two tight spots widened | 367 s | 8 / 24 | 32.6 m2 | yes |
| State Lattice, inflation 0.35 m | 220 s | 12 / 25 | 26.8 m2 | no |
| **Circle + NavFn, inflation 0.50 m, spots widened** | 551 s | 9 / 27 | **35.5 m2 (74%)** | yes |

Hybrid-A* cannot turn in place and got stuck at doorways. State Lattice was the fastest but MPPI stalled
in the 0.6 m gap into the living-room corner. A circle with a smaller inflation radius was slower but the
only setup that reached that corner, so it is the default. What stays unmapped is behind or under
furniture, out of a 2D lidar's sight.

## Problems found on the way

The Unity Robotics packages were last updated in 2023/2024 and are not tested on Unity 6 or ROS 2 Lyrical.
These are the issues that came up and how they were fixed:

| Symptom | Cause | Fix |
|---|---|---|
| Robot nose-dives, then cannot turn | Frame-only URDF links (camera frames, IMU) have no inertial data; the importer gives each 1 kg and 1 kg*m^2 | Tiny mass and inertia for those links |
| Camera turns pink after a reimport | Its materials are embedded in `r200.dae`; edits to embedded materials are lost on reimport | Extract them to URP `.mat` files and remap the model importer |
| Base drags on the floor | Caster colliders end up about 2 cm above the ground | Frictionless sphere casters level with the wheels |
| Wheels never reach their target speed | Articulation solver too coarse at 0.02 s | Fixed timestep 0.01 s, more solver iterations |
| Odometry drifts while standing still | A sleeping articulation keeps reporting its last joint velocity | Integrate wheel angle changes, like an encoder |
| Robot ignores Nav2 | Nav2 publishes `TwistStamped` on `/cmd_vel`, Unity listens for `Twist`; different types never connect | `enable_stamped_cmd_vel: false` in Nav2 params |
| No Nav2 node activates | `following_server` still created a stamped `/cmd_vel` publisher in the same process | Same parameter for that node too |

The import fixes run from the Unity menu `SimLab > Import TurtleBot3`.

## Credits

Furniture models: [Furniture Kit](https://kenney.nl/assets/furniture-kit) by Kenney, CC0 (`Assets/ThirdParty/KenneyFurnitureKit`).

## Next

1. LLM agent: natural-language command to a named goal, sent to Nav2.
2. Evaluation: 20 to 30 commands, success judged against the simulator's ground-truth pose.
3. Unity-side view of Nav2's belief: planned path and a "ghost" robot at the estimated pose.
