# unity-ros2-nav2-llm

A TurtleBot3 Waffle simulated in Unity, driven by ROS 2 Nav2, and commanded in plain language through a
small local LLM. Type "I'm thirsty, get me something cold" in the chat panel and the robot drives to the
fridge. Every part is measured against the simulator's ground truth.

- **Language understanding:** 27 of 29 test commands mapped to the right place (93%), 0.5 s per command
  on a laptop GPU (qwen3.5:4b through Ollama).
- **End to end:** 24 of 24 spoken-style commands handled in one run: the robot reached all 19 places it was
  sent to, and refused the 5 commands that name no place in the home.
- **Navigation:** 19 of 19 places on a full tour, median 17 s per goal. In Unity the robot stops a median
  4 cm from the goal (17 of 19 within 10 cm).

## Demo

Commands typed into the chat panel (5x speed, [full video](docs/commands.mp4)):

[![Commands](docs/commands_preview.gif)](docs/commands.mp4)

The robot maps the apartment on its own (8x speed, [full video](docs/mapping.mp4)):

[![Autonomous mapping](docs/mapping_preview.gif)](docs/mapping.mp4)

## How it works

```
            Unity 6.3 (Windows)                               ROS 2 Lyrical (Ubuntu 26.04 in WSL2)
 +---------------------------------------+          +----------------------------------------------+
 | TurtleBot3 Waffle (URDF, physics)      |          | ros_tcp_endpoint, robot_state_publisher       |
 |  DiffDriveController    <- /cmd_vel   |          | Nav2: AMCL, Smac 2D planner,                 |
 |  LaserScanSensor        -> /scan      | <- TCP ->|       Regulated Pure Pursuit, collision monitor|
 |  WheelOdometryPublisher -> /odom, /tf |   10000  |                                              |
 |  GroundTruthPublisher   -> (eval only)|          | simlab_agent serve:                          |
 |  Chat panel  -> /agent/command        |          |   command -> LLM -> place -> NavigateToPose  |
 |              <- /agent/status         |          |                     |                        |
 +---------------------------------------+          +---------------------|------------------------+
                                                                          v
                                                     Ollama on Windows (qwen3.5:4b, laptop GPU)
```

- **The LLM never produces coordinates.** It picks one of 19 named places, or "unknown", from a list in its
  prompt. The answer is constrained by a JSON schema, so the model cannot invent a place, and a wrong answer
  is a wrong place, never a pose inside a wall.
- **The places come from the scene, not from hand-written coordinates.** `SimLab > Export Furniture`
  writes every piece of furniture in the map frame; `make_places` puts a goal in front of each one, at least
  0.30 m from any obstacle on the robot's own map and reachable from the start.
- **Nav2 drives,** and the chat panel shows each stage: thinking, driving with the distance left, arrived or
  failed, plus the model's reason and how long it took.

## Results

### Understanding (LLM only, 29 commands)

| Category | Example | Correct |
|---|---|---|
| direct | "go to the fridge" | 4 / 4 |
| synonym | "go to the cooker" | 4 / 4 |
| intent | "I need to wash these dishes" | 5 / 5 |
| room | "go to the room where I sleep" | 3 / 4 |
| relational | "go to the table between the sofa and the TV" | 2 / 3 |
| not in this home | "take me to the bathroom", "dance for me" | 4 / 4 |
| Turkish | "buzdolabına git", "bodruma in" | 5 / 5 |
| **all** | | **27 / 29 (93%)** |

The two misses: "the room with the stove" went to the stove instead of the kitchen, and "the seat next to
the floor lamp" got "unknown", which is fair, since nothing in the place list says what stands next to
what. Command set: `eval/commands.yaml`; results: `eval/results/understanding-*`.

### Navigation (19 places in a row, judged by Unity's ground truth)

| | First tour | Now |
|---|---|---|
| Places reached | 16 / 19 | **19 / 19** |
| Recovery behaviors | 41 | **3** (all at the sofa, which it still reached) |
| Median time per goal | 17 s at 0.5 m/s | 17 s at 0.26 m/s (the real Waffle's top speed) |
| Localization error (AMCL vs truth) | not measured | **3.2 cm** median |
| Stop distance from the goal (truth) | not measured | **3.8 cm** median, 17 of 19 within 10 cm |

![Navigation tour](docs/navigation_tour.png)

*True path from Unity (blue: turning left, red: turning right, gray: straight) over Nav2's plans (green).*

## Making ROS agree with Unity

The first tours worked, but the robot weaved left and right in open rooms, froze next to chairs and changed
its route mid-way. Each link of the chain was measured against Unity's ground truth until the cause showed
up. The root was at the very start:

```
Unity physics -> wheel odometry -> SLAM map -> AMCL pose -> Nav2 decisions
```

| What was wrong | How it was found | Fix |
|---|---|---|
| The wheels crept about 3% against the floor, so odometry overstated every distance and turn | drive 1.2 m and three turns, compare odometry with Unity's pose | PhysX solver iterations 6/1 -> 30/15 on the robot: odometry within 0.4% |
| The SLAM map, built with that odometry, came out warped: -0.7 deg, rooms shifted up to 6.6 cm in different directions | `SimLab > Export True Map` writes the real occupancy from the scene's colliders; `eval/compare_map.py` fits the SLAM map onto it room by room | remap with the fix: within 0.2 deg and 1-2.5 cm in every room |
| 5 cm cells drew the 0.58 m kitchen gap as 0.50 m, closed for a 0.44 m robot | widest-path search on both maps | map and plan at 2.5 cm: the gap measures 0.55 m |
| AMCL was tuned for a noisy real lidar | lidar hits placed with AMCL's pose vs Unity's pose | more beams, more updates, tighter sensor model: 7 cm -> 3.2 cm |
| The wheel drive ignored slow commands (a 0.25 rad/s turn did nothing) | fixed-speed step tests | a PI loop on measured wheel speed, as motor firmware does |
| The route flipped between the two ways around the dining table | logs: the default behavior tree replans from scratch every second | replan only when the route is blocked |
| The robot froze when it faced a chair | collision monitor log: it checked a 0.22 m circle, so facing a chair counted as touching it | the real Waffle rectangle for the safety check |
| The robot weaved around a straight plan | plot of the true path against the plan | Regulated Pure Pursuit instead of MPPI; Smac 2D instead of NavFn |

ROS's map drawn over the Unity scene, before and after. The red obstacle cells now sit on the furniture edges:

![Map overlay before and after](docs/map_overlay_before_after.png)

The 1-3 cm left between AMCL and the truth matches the SLAM map's own offset from the true walls, so the
robot now localizes on its map almost exactly. Every Nav2 change is marked `SIMLAB` in
`ros2_ws/src/simlab_bringup/config/nav2_params.yaml` with the reason.

## Autonomous mapping

`ros2 launch simlab_bringup explore.launch.py` maps the apartment with no driver: SLAM Toolbox builds the map
(2.5 cm cells), Nav2 drives, and `frontier_explorer` keeps sending the robot to the edge of the known map,
then saves the map and returns to the start. `frontier_explorer` is its own generic package in
`ros2_ws/src`, written because `explore_lite` is not available for ROS 2 Lyrical. Unity draws the live map,
the frontiers, the explorer's goal and the planned path over the apartment.

## Stack

| Part | Version |
|---|---|
| Unity | 6000.3.29f1 (6.3 LTS), URP |
| ROS-TCP-Connector / URDF-Importer | v0.7.1 / v0.5.2 |
| ROS 2 | Lyrical Luth, Ubuntu 26.04 in WSL2 |
| Nav2 | 1.5.2 |
| LLM | qwen3.5:4b through Ollama on Windows; any OpenAI-compatible endpoint also works |

## Layout

The repo root is the Unity project.

```
Assets/Scenes/Room.unity          the test apartment
Assets/Scripts/                   drive (with wheel speed loop), lidar, odometry, ground truth, log filter
Assets/Scripts/Visualization/     chat panel, live map, plan and frontier overlays
Assets/UI/                        chat panel (UI Toolkit)
Assets/Editor/                    SimLab menu: import TurtleBot3, build apartment, export furniture, export true map
ros2_ws/src/simlab_bringup/       launch files, Nav2 params, map, furniture and places
ros2_ws/src/simlab_agent/         LLM agent, place builder, evaluations
ros2_ws/src/frontier_explorer/    autonomous mapping
eval/                             command set, map comparison, results
docs/                             images and videos
```

## Run it

One-time setup in WSL (Ubuntu 26.04, ROS 2 Lyrical installed from debs):

```bash
sudo apt install ros-lyrical-navigation2 ros-lyrical-nav2-bringup ros-lyrical-nav2-minimal-tb3-sim
mkdir -p ~/simlab_ws/src && cd ~/simlab_ws/src
git clone -b main-ros2 https://github.com/Unity-Technologies/ROS-TCP-Endpoint.git
for p in simlab_bringup simlab_agent frontier_explorer; do ln -s /mnt/c/<path to this repo>/ros2_ws/src/$p $p; done
cd ~/simlab_ws && colcon build --symlink-install
echo 'source ~/simlab_ws/install/setup.bash' >> ~/.bashrc
```

`--symlink-install` matters: the launch files read the params, map and places from `install/`, and a plain
build copies them, so later edits would be silently ignored.

On Windows, install Ollama, run `ollama pull qwen3.5:4b`, and let it listen beyond localhost
(`OLLAMA_HOST=0.0.0.0:11434`) with a firewall rule for the WSL subnet only. The agent finds Windows as WSL's
default gateway.

Then:

```bash
ros2 launch simlab_bringup sim_bridge.launch.py     # TCP bridge, robot frames, rviz2
# open the repo root in Unity 6.3, scene Assets/Scenes/Room.unity, press Play
ros2 launch simlab_bringup navigation.launch.py     # Nav2 on the saved map, start pose set automatically
ros2 run simlab_agent serve                         # then type in the chat panel in Unity
```

Evaluations:

```bash
ros2 run simlab_agent evaluate understanding --commands eval/commands.yaml --out eval/results
ros2 run simlab_agent evaluate navigation --out eval/results --label mytest
python3 eval/compare_map.py ros2_ws/src/simlab_bringup/maps/apartment.yaml \
    ros2_ws/src/simlab_bringup/maps/apartment_truth.yaml
```

## Problems found on the way

The Unity Robotics packages were last updated in 2023/2024 and are not tested on Unity 6 or ROS 2 Lyrical.

| Symptom | Cause | Fix |
|---|---|---|
| Robot nose-dives, then cannot turn | Frame-only URDF links have no inertial data; the importer gives each 1 kg | Tiny mass and inertia for those links |
| Camera turns pink after a reimport | Materials embedded in `r200.dae` are lost on reimport | Extract them to URP `.mat` files and remap |
| Base drags on the floor | Caster colliders end up about 2 cm above the ground | Frictionless sphere casters level with the wheels |
| Odometry drifts while standing still | A sleeping articulation keeps reporting its last joint velocity | Integrate wheel angle changes, like an encoder |
| Robot ignores Nav2 | Nav2 publishes `TwistStamped`, Unity listens for `Twist` | `enable_stamped_cmd_vel: false` |
| Wheels creep, odometry 3% off | PhysX default solver iterations | 30 / 15 iterations on the robot |
| Slow commands do nothing | Velocity drive without feedback | PI loop on measured wheel speed |
| Unity's Recorder slows the sim to a third of real time | Encoding in the editor; ROS keeps the wall clock | Record the Game view with ffmpeg instead |
| Console flooded with connection errors while ROS is down | ROS-TCP-Connector logs every reconnect attempt | `RosLogFilter`: one warning, one line when connected |

## Credits

Furniture models: [Furniture Kit](https://kenney.nl/assets/furniture-kit) by Kenney, CC0
(`Assets/ThirdParty/KenneyFurnitureKit`). TurtleBot3 URDF and meshes from `nav2_minimal_tb3_sim` (Apache 2.0).

## Next

1. Arrival evaluation for all 29 test commands, end to end, with a free cloud model next to the local one.
2. Place descriptions that say what stands next to what, to fix the relational miss.
3. Publish `frontier_explorer` as its own repository.
