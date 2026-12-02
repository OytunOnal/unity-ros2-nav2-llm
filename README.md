# unity-ros2-nav2-llm

A TurtleBot3 Waffle simulated in Unity, driven by ROS 2 Nav2, that you send around an apartment in plain
words. Type "I'm thirsty, get me something cold" and it drives to the fridge. Ask it to dance and it stays
where it is and says it doesn't know that place.

**What it is.** Unity plays the real world: physics, a raycast lidar, wheel encoders. ROS 2 runs the robot
as it would run a real one: SLAM, localization, planning, control. A small language model on the laptop's
GPU turns a sentence into one of 19 named places, and Nav2 drives there. Every result is checked against
the robot's true position in Unity, which the robot itself never sees.

**Status.** Works end to end on a Windows laptop with ROS 2 in WSL2. Built over a few days in December 2026
as my way into robotics simulation, coming from game development in Unity.

[Measurements](docs/MEASUREMENTS.md) · [Making ROS agree with Unity](docs/ROS-UNITY.md)

## Demo

24 commands typed into the chat panel, five of them about places that do not exist (5x speed,
[video](docs/commands.mp4)):

[![Commands typed into the chat panel](docs/commands_preview.gif)](docs/commands.mp4)

The robot mapping the apartment on its own (8x speed, [video](docs/mapping.mp4)):

[![Autonomous mapping](docs/mapping_preview.gif)](docs/mapping.mp4)

## Results

| | |
|---|---|
| Commands understood (29 test commands, model only) | 27 / 29, about 0.5 s each |
| End to end, from command to robot at the place | 24 / 24: 19 places reached, 5 non-places refused |
| Full tour of all 19 places | 19 / 19, median 17 s per goal, 3 recoveries |
| Where it stops, measured in Unity | median 3.8 cm from the goal |
| Localization error, measured in Unity | median 3.2 cm |

The first full tour reached 16 of 19 places with 41 recovery behaviors. How it got from there to here is the
interesting part of this project: [Making ROS agree with Unity](docs/ROS-UNITY.md).

## How it works

```
             Unity 6.3 (Windows)                              ROS 2 Lyrical (Ubuntu 26.04, WSL2)
 +----------------------------------------+           +--------------------------------------------+
 | TurtleBot3 Waffle, imported from URDF   |           | Nav2: AMCL, Smac 2D, Regulated Pure Pursuit |
 |   DiffDriveController   <- /cmd_vel     |  TCP      |       collision monitor                    |
 |   LaserScanSensor       -> /scan        | <------>  |                                            |
 |   WheelOdometryPublisher-> /odom, /tf   |  10000    | simlab_agent:                              |
 | Chat panel  -> /agent/command           |           |   sentence -> LLM -> place -> Nav2 goal    |
 |             <- /agent/status            |           +---------------------|----------------------+
 +----------------------------------------+                                 v
                                                        Ollama on Windows, qwen3.5:4b on the GPU
```

The language model never produces coordinates. It chooses one of the 19 places listed in its prompt, or
"unknown", and a JSON schema holds it to that list. A wrong answer is a wrong place, never a pose inside a
wall. The places themselves come from the scene: Unity exports every piece of furniture, and a goal is put
in front of each one on the robot's own map, where it can stand and turn around.

## Decisions

| The decision | What forced it |
|---|---|
| **The model picks from a list; it never writes a position.** | A robot that can be talked into driving to (3.2, -1.0) can be talked into a wall. The list also makes "unknown" a normal answer. |
| **Every result is judged by Unity's ground truth.** | Nav2 reported success for arrivals 37 cm off the goal. The robot's own estimate cannot grade itself. |
| **Fix the physics before tuning navigation.** | The wheels crept 3%, the map came out warped, and every Nav2 symptom traced back to that. Tuning Nav2 first made it worse. |
| **Replan only when the route is blocked.** | Planning from scratch every second made the robot switch between two routes around the dining table, halfway through. |
| **Plan with a circle, check safety with the real outline.** | With the circle in the safety check, facing a chair counted as touching it and the robot froze. |
| **Map at 2.5 cm.** | The kitchen gap is 0.58 m for a 0.44 m robot; at 5 cm cells one cell of noise closed it. |

## Run it

In WSL (Ubuntu 26.04 with ROS 2 Lyrical from debs):

```bash
sudo apt install ros-lyrical-navigation2 ros-lyrical-nav2-bringup ros-lyrical-nav2-minimal-tb3-sim
mkdir -p ~/simlab_ws/src && cd ~/simlab_ws/src
git clone -b main-ros2 https://github.com/Unity-Technologies/ROS-TCP-Endpoint.git
for p in simlab_bringup simlab_agent frontier_explorer; do ln -s /mnt/c/<this repo>/ros2_ws/src/$p $p; done
cd ~/simlab_ws && colcon build --symlink-install
```

Build with `--symlink-install`: the launch files read the parameters, map and places from `install/`, and
a plain build copies them, so later edits would be ignored without a word.

On Windows, install Ollama and run `ollama pull qwen3.5:4b`. WSL reaches it through its default gateway, so
Ollama has to listen beyond localhost (`OLLAMA_HOST=0.0.0.0:11434`); allow only the WSL subnet in the
firewall.

Then:

```bash
ros2 launch simlab_bringup sim_bridge.launch.py   # bridge, robot frames, rviz2
# open the repo root in Unity 6.3, scene Assets/Scenes/Room.unity, press Play
ros2 launch simlab_bringup navigation.launch.py   # Nav2 on the saved map
ros2 run simlab_agent serve                       # then type in the chat panel
```

`ros2 launch simlab_bringup explore.launch.py` maps the apartment from scratch instead. The evaluation
commands are in [MEASUREMENTS.md](docs/MEASUREMENTS.md).

## What is where

The repo root is the Unity project.

```
Assets/Scripts/                 robot drive, lidar, odometry, ground truth, chat panel, overlays
Assets/Editor/                  SimLab menu: import the robot, build the apartment, export furniture and the true map
ros2_ws/src/simlab_bringup/     launch files, Nav2 parameters, map, places
ros2_ws/src/simlab_agent/       the agent, the place builder, the evaluations
ros2_ws/src/frontier_explorer/  autonomous mapping (explore_lite is not available for Lyrical)
eval/                           test commands, map comparison, results
```

| Part | Version |
|---|---|
| Unity | 6000.3.29f1 (6.3 LTS), URP |
| ROS-TCP-Connector / URDF-Importer | v0.7.1 / v0.5.2 |
| ROS 2 / Nav2 | Lyrical Luth / 1.5.2 |
| Language model | qwen3.5:4b through Ollama; any OpenAI-compatible endpoint also works |

## What I learned

1. **The simulator is also a measuring instrument.** Knowing the true pose turned guesses into tests:
   instead of "the robot seems to drift", the odometry was 3.4% long.
2. **Symptoms show up two links away from the cause.** The weaving, the freezing and the route changes all
   looked like Nav2 problems. The first cause was friction in the physics engine.
3. **Default settings assume a real robot.** AMCL's defaults expect a noisy lidar and slipping wheels.
   With a noise-free simulated lidar, tuning it for the sensor it actually has halved the error.
4. **Check what actually ran.** Two of my tours ran the previous day's files from `install/`. Each run's log
   now shows which planner and controller it loaded.

## Credits

Furniture: [Furniture Kit](https://kenney.nl/assets/furniture-kit) by Kenney, CC0. TurtleBot3 URDF and
meshes from `nav2_minimal_tb3_sim` (Apache 2.0). Speed limits from the
[ROBOTIS TurtleBot3 specifications](https://emanual.robotis.com/docs/en/platform/turtlebot3/features/).
