# Measurements

Every number in the README comes from here, and every number here comes from a file in
[`eval/results/`](../eval/results). Ground truth is the robot's pose in Unity, published on
`/ground_truth/pose` for the evaluations only; nothing on the robot's side reads it.

All runs: Windows 11 laptop with a 6 GB NVIDIA GPU, Unity 6.3 in the editor, ROS 2 Lyrical in WSL2,
qwen3.5:4b through Ollama on the same GPU.

## 1. Understanding: does the model pick the right place?

29 commands in [`eval/commands.yaml`](../eval/commands.yaml), each listing every place that counts as
correct. The model only answers; the robot does not move.
`ros2 run simlab_agent evaluate understanding --commands eval/commands.yaml --out eval/results`

| Category | Example | Correct |
|---|---|---|
| direct | "go to the fridge" | 4 / 4 |
| synonym | "go to the cooker" | 4 / 4 |
| intent | "I need to wash these dishes" | 5 / 5 |
| room | "go to the room where I sleep" | 3 / 4 |
| relational | "go to the table between the sofa and the TV" | 2 / 3 |
| not in this home | "take me to the bathroom", "dance for me" | 4 / 4 |
| Turkish | "buzdolabına git", "bodruma in" | 5 / 5 |
| **all** | | **27 / 29 (93%)**, median 0.53 s |

The two misses:

| Command | Expected | Got | Why |
|---|---|---|---|
| "head over to the room with the stove" | kitchen | stove | read "stove", ignored "room" |
| "go to the seat next to the floor lamp" | armchair | unknown | fair: the place list says nothing about what stands next to what |

## 2. End to end: command in, robot at the place

24 commands sent one after another through the agent, the same path as typing in the chat panel. This is
the run in the README video. File: `end-to-end-qwen3.5-4b-20261202.jsonl`.

| | |
|---|---|
| Commands | 24 |
| Robot reached the place it was sent to | 19 / 19 |
| Commands with no place in the home, refused without moving | 5 / 5 ("go to the garage", "dance for me", "take me to the bathroom", "what's the weather like?", "bodruma in") |
| Model time per command | median 0.79 s (4.4 s for the first, while the model loads) |
| Driving time per command | median 19.4 s, longest 45.8 s |

## 3. Navigation: all 19 places in a row

No language model: the robot is sent to every place in `places.yaml` in turn, starting from the hallway.
`ros2 run simlab_agent evaluate navigation --out eval/results --label <name>`

| | First tour (2026-12-01) | Final (2026-12-02) |
|---|---|---|
| Places reached | 16 / 19 | **19 / 19** |
| Recovery behaviors (spin, back up, wait) | 41 | 3, all on the way to the sofa |
| Median time per goal | 17 s | 17 s |
| Top speed | 0.5 m/s (made up) | 0.26 m/s (the real Waffle) |
| Distance from the goal where it stopped, in Unity | not measured | median 3.8 cm; 17 of 19 within 10 cm; worst 20.7 cm |
| AMCL position error vs Unity | not measured | median 3.2 cm, 90th percentile 5.1 cm |

Files: `navigation-circle-20261201-184206.*` (first) and `navigation-final-20261202-040740.*` (final).
The intermediate tours behind each change are in the same folder and in
[ROS-UNITY.md](ROS-UNITY.md).

## 4. Map accuracy: SLAM map against the real apartment

`SimLab > Export True Map` writes the apartment's occupancy at the lidar's height (14 cm) from the scene's
colliders, at 1 cm. [`eval/compare_map.py`](../eval/compare_map.py) fits each room of the SLAM map onto it
(ICP) and reports how far it had to move and turn.

| Room | Old map: shift, rotation | Current map: shift, rotation |
|---|---|---|
| whole map | -0.70° | -0.20° |
| hallway | (-0.4, 0.0) cm, -0.01° | (-0.1, -0.1) cm, +0.09° |
| bedroom | (-0.7, -0.9) cm, -0.44° | (+0.8, +0.2) cm, +0.06° |
| kitchen | (+3.9, +5.3) cm, -1.15° | (+1.3, +1.6) cm, -0.03° |
| living room | (+3.1, -0.8) cm, -0.26° | (+2.5, +0.5) cm, -0.19° |

Old map: 5 cm cells, built while the wheels crept about 3%. Current map: 2.5 cm cells, creep fixed. The
narrow gaps on the way to the kitchen and the TV are 0.58 m wide in Unity; the old 5 cm map drew them
0.60 m, a 5 cm map built after the fix drew them 0.50 m, and the 2.5 cm map draws them 0.55 m.

## 5. Odometry and wheel drive

Fixed commands with no Nav2 in the loop, compared with Unity.

| | Before | After |
|---|---|---|
| Odometry distance / true distance (1.2 m straight) | 1.034 | 1.004 |
| Odometry turn / true turn (two turns at 1 rad/s) | 1.034 | 1.004 |
| Turn speed reached for 0.25 rad/s commanded | 0.03 | 0.23 |
| Turn speed reached for 1.0 rad/s commanded | 0.77 | 0.96 |
