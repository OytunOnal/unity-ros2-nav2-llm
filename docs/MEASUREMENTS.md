# Measurements

Every number in the README comes from here, and every number here comes from a file in
[`eval/results/`](../eval/results). Ground truth is the robot's pose in Unity, published on
`/ground_truth/pose` for the evaluations only; nothing on the robot's side reads it.

All runs: Windows 11 laptop with a 6 GB NVIDIA GPU, Unity 6.3 in the editor, ROS 2 Lyrical in WSL2,
qwen3.5:4b through Ollama on the same GPU.

## 1. Understanding: does the model pick the right place?

The model only answers; the robot does not move. Each command lists every place that counts as correct.
`ros2 run simlab_agent evaluate understanding --commands <file> --out eval/results`

**Test set:** 29 commands in [`eval/commands.yaml`](../eval/commands.yaml).

| Category | Example | First run | After the fix |
|---|---|---|---|
| direct | "go to the fridge" | 4 / 4 | 4 / 4 |
| synonym | "go to the cooker" | 4 / 4 | 4 / 4 |
| intent | "I need to wash these dishes" | 5 / 5 | 5 / 5 |
| room | "head over to the room with the stove" | 3 / 4 | 4 / 4 |
| relational | "go to the seat next to the floor lamp" | 2 / 3 | 3 / 3 |
| not in this home | "take me to the bathroom", "dance for me" | 4 / 4 | 4 / 4 |
| Turkish | "buzdolabına git", "bodruma in" | 5 / 5 | 5 / 5 |
| **all** | | **27 / 29**, median 0.53 s | **29 / 29**, median 0.63 s |

The first run missed "the room with the stove" (it answered stove) and "the seat next to the floor lamp" (it
answered unknown, fairly, since nothing said what stood next to what). The fix:

- Each place's description now names what stands within 0.5 m of it, taken from the furniture positions:
  "the armchair; next to the sofa, the floor lamp and a potted plant".
- Two rules in the prompt: a room asked for by something in it is the room; to go next to something, the
  place is that thing.

The neighbor descriptions first broke a command that had worked: "move next to the bedside table" went to
the bed, whose description now says "next to the nightstand". The second rule fixed that.

**New commands:** 9 commands in [`eval/commands_heldout.yaml`](../eval/commands_heldout.yaml), committed
before the fix and run once, after it. They check whether the fix learned the rule or only the test set.

| Category | Example | Correct |
|---|---|---|
| room | "take me to the room with the TV", "salona git" | 4 / 4 |
| relational | "go to the cabinet next to the bed" | 2 / 4 |
| not a place | "go to the plant" | 0 / 1 |
| **all** | | **6 / 9** |

The misses: "the table next to the sofa" went to the dining table, "the small cabinet next to the wardrobe"
got unknown, and "go to the plant" went to the armchair beside the plant, although the prompt says that a
neighbor is not a place. The room rule generalizes; describing places by their neighbors only half works
with this 4B model. These nine are now spent as a check: a further fix needs new commands to test it.

## 2. End to end: command in, robot at the place

The 24 commands from the README video, in [`eval/commands_demo.yaml`](../eval/commands_demo.yaml), sent one
after another through the agent and Nav2, with the prompt after the understanding fix. A row counts only if
the model chose the right place and the robot really ended up within 0.25 m of it in Unity, or, for a
command that names no place in the home, did not move.
`ros2 run simlab_agent evaluate end-to-end --commands eval/commands_demo.yaml --out eval/results`

| | |
|---|---|
| Handled correctly | **24 / 24** |
| Model chose the right place | 24 / 24 |
| Robot within 0.25 m of the place, in Unity | 19 / 19; median 3.6 cm, worst 12.7 cm |
| Commands with no place in the home, robot did not move | 5 / 5 ("go to the garage", "dance for me", "take me to the bathroom", "what's the weather like?", "bodruma in") |
| Model time per command | median 0.81 s |
| Driving time per command | median 21.1 s, longest 37.0 s; 3 recovery behaviors in all |

File: `end-to-end-commands_demo-qwen3.5-4b-20261202-051443.*`. The video itself was recorded earlier, before
the understanding fix and without the check in Unity; its log is `end-to-end-qwen3.5-4b-20261202.jsonl`.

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
| AMCL position error vs Unity, at each goal | not measured | median 3.4 cm, 90th percentile 5.4 cm |

Files: `navigation-circle-20261201-184206.*` (first) and `navigation-final-20261202-040740.*` (final).

![The final tour: the true path in Unity, with Nav2 plans in green](navigation_tour.png)
The intermediate tours behind each change are in the same folder and in
[ROS-UNITY.md](ROS-UNITY.md).

## 4. Map accuracy: SLAM map against the real apartment

`SimLab > Export True Map` writes the apartment's occupancy at the lidar's height (14 cm) from the scene's
colliders, at 1 cm. `ros2 run simlab_agent compare_map <slam map.yaml> <true map.yaml>` fits each room of
the SLAM map onto it (ICP) and reports how far it had to move and turn.

![The SLAM map before and after the creep fix, beside the true map](map_before_after.png)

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
