<div align="center">
  <img src="docs/media/masthead.svg" alt="unity-ros2-nav2-llm" width="880">
  <p>A TurtleBot3 simulated in Unity, driven by ROS 2 Nav2, and told where to go in plain words.</p>
  <p>
    <img src="https://img.shields.io/badge/Unity-6.3%20LTS-2b8a80" alt="Unity 6.3 LTS">
    <img src="https://img.shields.io/badge/ROS%202-Lyrical-2b8a80" alt="ROS 2 Lyrical">
    <img src="https://img.shields.io/badge/Nav2-1.5.2-2b8a80" alt="Nav2 1.5.2">
    <img src="https://img.shields.io/badge/LLM-qwen3.5%3A4b%20on%20Ollama-2b8a80" alt="LLM: qwen3.5:4b on Ollama">
    <a href="LICENSE"><img src="https://img.shields.io/badge/licence-Apache%202.0-2b8a80" alt="Licence: Apache 2.0"></a>
  </p>
  <p>
    <a href="#results">Results</a> ·
    <a href="#how-it-works">How it works</a> ·
    <a href="#run-it">Run it</a> ·
    <a href="docs/MEASUREMENTS.md">Measurements</a> ·
    <a href="docs/ROS-UNITY.md">Making ROS agree with Unity</a>
  </p>
</div>

<p align="center">
  <a href="docs/commands.mp4"><img src="docs/commands_preview.gif" alt="Commands typed into the chat panel on the right; the robot drives to each place in the apartment on the left" width="880"></a>
  <br>
  <sub>24 commands typed into the chat panel, five of them for places that are not in the home. 5x speed, <a href="docs/commands.mp4">full video</a>.</sub>
</p>

Type "I'm thirsty, get me something cold" and the robot drives to the fridge. Ask it to dance and it stays
put and says it doesn't know that place.

**What it is.** Unity is the world: physics, a lidar, wheel encoders. ROS 2 is the robot: it maps, finds
itself on the map, plans and drives, the way it would on real hardware. A small language model on the
laptop's GPU turns a sentence into one of 19 places in the apartment. Every result is checked against the
robot's true position in Unity, which the robot itself never sees.

**Status.** Works end to end on one Windows laptop, with ROS 2 in WSL2. I built it in a few days in
December 2026, coming from game development in Unity and moving into robotics simulation.

<details>
<summary>Contents</summary>

- [Mapping](#mapping)
- [Results](#results)
- [How it works](#how-it-works)
- [Decisions](#decisions)
- [Making ROS agree with Unity](#making-ros-agree-with-unity)
- [Run it](#run-it)
- [What is where](#what-is-where)
- [What I learned](#what-i-learned)
- [Credits and licence](#credits-and-licence)

</details>

## Mapping

Before it can be sent anywhere, the robot maps the apartment on its own: it keeps driving to the edge of what
it has seen until nothing is left.

<p align="center">
  <a href="docs/mapping.mp4"><img src="docs/mapping_preview.gif" alt="The map grows over the apartment as the robot explores it" width="720"></a>
  <br>
  <sub>Autonomous mapping, 8x speed, <a href="docs/mapping.mp4">full video</a>.</sub>
</p>

## Results

| | |
|---|---|
| Commands understood, test set (29 commands, model only) | 29 / 29, about 0.6 s each |
| Commands understood, new commands written before the last fix | 6 / 9 |
| From command to robot at the place, checked in Unity | 24 / 24: 19 places reached, 5 non-places refused |
| Tour of all 19 places | 19 / 19, median 17 s per goal |
| Where it stops, measured in Unity | median 3.8 cm from the goal |
| How well it knows where it is, measured in Unity | median 3.4 cm off |

The test set started at 27 of 29. Fixing its two misses took it to 29, but the nine commands written
before the fix scored 6: asking for a room by what is in it now works, places described by what stands next
to them work half the time. The first navigation tour reached 16 of 19. Every number, with the file it comes
from, is in [MEASUREMENTS.md](docs/MEASUREMENTS.md).

## How it works

```mermaid
%%{init:{"theme":"base","themeVariables":{
"primaryColor":"#1f2631","primaryTextColor":"#f4f6f9","primaryBorderColor":"#3d4858",
"lineColor":"#3fd6c6","secondaryColor":"#1f2631","tertiaryColor":"#151a22",
"clusterBkg":"#151a22","clusterBorder":"#2c3541","edgeLabelBackground":"#151a22","titleColor":"#8b98a9"
},"flowchart":{"wrappingWidth":260,"curve":"basis"}}}%%
flowchart LR
  subgraph UNITY["Unity 6.3 · the world"]
    ROBOT["<b>TurtleBot3 Waffle</b><br/>physics, lidar, wheel encoders"]
    CHAT["<b>Chat panel</b>"]
  end
  subgraph ROS["ROS 2 Lyrical in WSL2 · the robot"]
    NAV["<b>Nav2</b><br/>localize, plan, drive"]
    AGENT["<b>simlab_agent</b><br/>sentence to place"]
  end
  LLM["<b>qwen3.5:4b</b><br/>Ollama, laptop GPU"]
  ROBOT -- "lidar, odometry" --> NAV
  NAV -- "velocity" --> ROBOT
  CHAT -- "command" --> AGENT
  AGENT -- "progress" --> CHAT
  AGENT <-->|"which place?"| LLM
  AGENT -- "goal" --> NAV
  classDef key fill:#0e2b27,stroke:#3fd6c6,stroke-width:2px,color:#f4f6f9
  class ROBOT,NAV,AGENT key
```

The language model never gives coordinates. It picks one of the 19 places listed in its prompt, or
"unknown". The request carries a JSON schema with that list, and any answer outside it is read as
"unknown". So a wrong answer is a wrong place, never a point inside a wall.

The places come from the scene. Unity exports every piece of furniture, and a goal is put in front of each
one, on the robot's own map, where it has room to stand and turn.

## Decisions

| The decision | What forced it |
|---|---|
| **The model picks from a list. It never writes a position.** | A robot you can talk into driving to (3.2, -1.0) can be talked into a wall. A list also makes "unknown" a normal answer. |
| **Every result is judged by Unity's ground truth.** | Nav2 reported success for stops 37 cm away from the goal. The robot cannot grade itself. |
| **Fix the physics before tuning navigation.** | The wheels slipped 3%, so the map came out bent, and the navigation problems traced back to that. Tuning Nav2 first made it worse. |
| **Plan again only when the route is blocked.** | Planning from scratch every second made the robot switch between two routes around the dining table, halfway there. |
| **Plan with a circle, check safety with the real shape.** | With a circle in the safety check, facing a chair counted as touching it, and the robot froze. |
| **Map at 2.5 cm.** | The gap into the kitchen is 0.58 m for a 0.44 m robot. At 5 cm per cell, one cell of noise closed it. |

## Making ROS agree with Unity

The first tours worked, but the robot weaved in open rooms, froze next to chairs and changed its route
halfway. Measuring each step against Unity's ground truth led back to the wheels: they slipped 3% on the
floor, which bent the map, which threw off the robot's sense of where it was.

<p align="center">
  <img src="docs/map_overlay_before_after.png" alt="ROS's map drawn over the Unity scene: before the fix the red obstacle cells stick out past the furniture, after it they sit on the edges" width="880">
</p>

The full chain, the fixes, and the mistakes I made along the way: [Making ROS agree with Unity](docs/ROS-UNITY.md).

## Run it

In WSL (Ubuntu 26.04, ROS 2 Lyrical installed from debs):

```bash
sudo apt install ros-lyrical-navigation2 ros-lyrical-nav2-bringup ros-lyrical-nav2-minimal-tb3-sim
mkdir -p ~/simlab_ws/src && cd ~/simlab_ws/src
git clone -b main-ros2 https://github.com/Unity-Technologies/ROS-TCP-Endpoint.git
for p in simlab_bringup simlab_agent frontier_explorer; do ln -s /mnt/c/<this repo>/ros2_ws/src/$p $p; done
cd ~/simlab_ws && colcon build --symlink-install
```

Keep `--symlink-install`. The launch files read the settings, map and places from `install/`, and a normal
build copies them there, so your later edits would be ignored.

On Windows, install Ollama and run `ollama pull qwen3.5:4b`. WSL reaches Windows through its default
gateway, so Ollama must listen beyond localhost (`OLLAMA_HOST=0.0.0.0:11434`). Open the firewall to the WSL
subnet only.

Then:

```bash
ros2 launch simlab_bringup sim_bridge.launch.py   # bridge, robot frames, rviz2
# open the repo root in Unity 6.3, scene Assets/Scenes/Room.unity, press Play
ros2 launch simlab_bringup navigation.launch.py   # Nav2 on the saved map
ros2 run simlab_agent serve                       # then type in the chat panel
```

To map the apartment from scratch, run `ros2 launch simlab_bringup explore.launch.py` instead of the
navigation launch, then rebuild the places on the new map (after `SimLab > Export Furniture` in Unity):

```bash
cd ~/simlab_ws/src/simlab_bringup
ros2 run simlab_agent make_places config/furniture.json maps/apartment.yaml config/places.yaml
```

The evaluation commands are in [MEASUREMENTS.md](docs/MEASUREMENTS.md).

## What is where

The repo root is the Unity project.

| Path | What |
|---|---|
| `Assets/Scripts/` | robot drive, lidar, odometry, ground truth, chat panel, map and plan overlays |
| `Assets/Editor/` | `SimLab` menu: import the robot, build the apartment, export the furniture and the true map |
| `ros2_ws/src/simlab_bringup/` | launch files, Nav2 settings (each change marked `SIMLAB` with its reason), map, places |
| `ros2_ws/src/simlab_agent/` | the agent, the place builder, the evaluations, the map comparison |
| `ros2_ws/src/frontier_explorer/` | autonomous mapping, because `explore_lite` is not available for Lyrical |
| `eval/` | test commands and every result file |

Unity 6000.3.29f1 with URP, ROS-TCP-Connector v0.7.1 and URDF-Importer v0.5.2. Any OpenAI-compatible
endpoint can replace Ollama.

## What I learned

1. **The simulator is a measuring tool too.** Knowing the true position turns "it seems to drift" into a
   number you can fix.
2. **The cause is often two steps before the symptom.** What looked like navigation problems started in the
   physics engine.
3. **Defaults are made for real robots.** A clean simulated sensor needs its own tuning.
4. **Check what actually ran.** Two of my test runs used the previous day's files without saying so.
5. **Keep some test commands away from the fix.** Without them, 29 of 29 would have been the whole story.

## Credits and licence

The code and documents in this repository are under the [Apache License 2.0](LICENSE).

Furniture: [Furniture Kit](https://kenney.nl/assets/furniture-kit) by Kenney, CC0. TurtleBot3 URDF and
meshes from `nav2_minimal_tb3_sim`, Apache 2.0. Speed limits from the
[ROBOTIS TurtleBot3 specifications](https://emanual.robotis.com/docs/en/platform/turtlebot3/features/).
