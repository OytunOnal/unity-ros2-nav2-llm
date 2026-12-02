# Making ROS agree with Unity

The first full tour reached 16 of 19 places, and watching it was worse than the number: the robot weaved
left and right in open rooms, froze next to chairs, and changed its route halfway through a doorway. Each
symptom had a plausible Nav2 fix, and several of those fixes made things worse. What worked was measuring
each link of the chain against Unity's ground truth, starting from the bottom:

```
Unity physics -> wheel odometry -> SLAM map -> AMCL pose -> Nav2 decisions
```

The root cause turned out to be at the very start, in the physics, two links away from where the symptoms
showed. The numbers are in [MEASUREMENTS.md](MEASUREMENTS.md); every Nav2 setting below is marked
`SIMLAB` in [`nav2_params.yaml`](../ros2_ws/src/simlab_bringup/config/nav2_params.yaml) with its reason.

## What was wrong, and how it showed up

| Link | What was wrong | How it was found | Fix |
|---|---|---|---|
| Physics | The wheels crept about 3% against the floor. Geometry matched (wheel radius 0.033 m, separation 0.288 m), penetration was 0.16 mm, but the friction did not hold. | Drive 1.2 m straight and turn twice in place; compare odometry with Unity. Both came out 3.4% long. | PhysX solver iterations on the robot from Unity's default 6 / 1 to 30 / 15: odometry within 0.4%. |
| Physics | The wheel drive ignored slow commands: 0.25 rad/s did not turn the robot at all, and fast commands reached about 77%. Nav2 kept correcting, so the robot weaved. | Step tests: fixed `cmd_vel`, measured turn rate. | A PI loop on measured wheel speed in `DiffDriveController`, like a motor controller's firmware. |
| Map | Built with creeping odometry, the SLAM map came out warped: -0.7° overall, rooms shifted in different directions, the kitchen most (farthest from the start). | A true map exported from the scene's colliders, and `compare_map.py` fitting the SLAM map onto it room by room. | Remap after the physics fix. |
| Map | At 5 cm cells, a 0.58 m gap on the way to the kitchen came out 0.50 m, closed for a 0.44 m robot. | Widest-path search on both maps. | Map and plan at 2.5 cm (`slam_toolbox` settings now live in `nav2_params.yaml`). |
| Localization | AMCL was tuned for a noisy real lidar and odometry that slips. It localized about 7 cm off, so the lidar marked chair legs a few cm from where the map had them. | Lidar hits placed on the map twice, with Unity's pose and with AMCL's. With Unity's pose they landed on the map; with AMCL's, 1-3% were more than 10 cm off. | More beams, more frequent updates, a tighter sensor model: 3.2 cm. |
| Nav2 | The route flipped between the two ways around the dining table. | Logs: the default behavior tree plans from scratch every second, and the two routes cost about the same. | A behavior tree that replans only when the route is blocked. |
| Nav2 | The robot froze when it faced a chair. | Collision monitor log: it checked a 0.22 m circle, so facing a chair counted as touching it, and every motion, turning away included, was blocked. | The real Waffle rectangle for the safety check only. |
| Nav2 | The robot weaved around a straight plan; the plan itself followed the 5 cm grid in steps. | The true path plotted over the plans. | Regulated Pure Pursuit instead of MPPI; Smac 2D instead of NavFn. |
| Goals | The robot stopped up to 25 cm short, sometimes pressed against the TV stand, and the next goal could not start. | Planner error START_OCCUPIED after specific pairs of goals. | Goal tolerance 0.10 m; when the side of a piece of furniture it faces is blocked, approach from its most open side. |

ROS's map drawn over the Unity scene before and after. The red obstacle cells now sit on the furniture
edges:

![Map overlay before and after](map_overlay_before_after.png)

What is left: AMCL is 1-3 cm off in each room, and that matches the SLAM map's own offset from the true
walls. The robot now localizes on its map almost exactly; the map is the remaining error.

## Things I got wrong on the way

- A probe that blocked while waiting for TF made the timing look broken (513 failed lookups). The real
  latency was 30-45 ms.
- Comparing maps, I counted a cell's position from its centre instead of its corner, and chased a uniform
  1.7 cm shift that did not exist.
- `colcon build` copies the params, map and places into `install/`, and two tours silently ran the previous
  day's files. The workspace is now built with `--symlink-install`, and each tour's log is checked for the
  plugins it loaded.
- Unity's Recorder slowed the simulation to a third of real time while ROS kept the wall clock, so the robot
  "made no progress". The videos are screen captures with ffmpeg instead; Unity stays at 60 fps.

## Older problems: the Unity Robotics packages on Unity 6 and ROS 2 Lyrical

These packages were last updated in 2023/2024 and are not tested on either.

| Symptom | Cause | Fix |
|---|---|---|
| Robot nose-dives, then cannot turn | Frame-only URDF links have no inertial data; the importer gives each 1 kg | Tiny mass and inertia for those links |
| Camera turns pink after a reimport | Materials embedded in `r200.dae` are lost on reimport | Extract them to URP `.mat` files and remap |
| Base drags on the floor | Caster colliders end up about 2 cm above the ground | Frictionless sphere casters level with the wheels |
| Odometry drifts while standing still | A sleeping articulation keeps reporting its last joint velocity | Integrate wheel angle changes, like an encoder |
| Robot ignores Nav2 | Nav2 publishes `TwistStamped`, Unity listens for `Twist` | `enable_stamped_cmd_vel: false` |
| Console fills with connection errors while ROS is down | ROS-TCP-Connector logs every reconnect attempt | `RosLogFilter`: one warning, one line when connected |
