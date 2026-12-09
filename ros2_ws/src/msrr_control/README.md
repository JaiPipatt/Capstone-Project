# msrr_control

Central controller that self-assembles N identical modules (differential drive,
square body, EP faces) into a target shape. Runs in Gazebo (poses from Gazebo
ground truth) or on the real modules (poses from the overhead AprilTag camera,
package `msrr_localization`). RViz shows the plan in both cases.

## Build

```bash
cd ros2_ws
colcon build --packages-select msrr_control msrr_localization my_robot_description
source install/setup.bash
```

Dependencies: ROS 2 (Humble/Fortress setup used here), `numpy`, `scipy`,
`ros_gz_sim`, `ros_gz_bridge`, `rviz2`, `teleop_twist_keyboard` (teleop only), `xterm` (teleop only).

Pick simulation or the real modules with one argument:

```bash
ros2 launch msrr_control algo.launch.py robot:=sim    # Gazebo, poses from ground truth (default)
ros2 launch msrr_control algo.launch.py robot:=real   # real modules, poses from AprilTags
```

`algo.launch.py` just includes the matching file below and passes every other
argument through (e.g. `robot:=sim gui:=false`, `robot:=real algo:=false`).

| | Simulation (`robot:=sim`) | Real robot (`robot:=real`) |
|---|---|---|
| Launch file | `algo_sim.launch.py` | `msrr_localization localization.launch.py` + `algo_real.launch.py` |
| Parameters | `config/algo_sim.yaml` | `config/algo_real.yaml` |
| Poses from | `/module_i/ground_truth/odom` (Gazebo) | `/module_i/fused/odom` (camera + encoders, `fusion_node`) |
| RViz config | `rviz/sim.rviz` | `msrr_localization/rviz/localization.rviz` (opened by localization) |

## Run the assembly in simulation

One terminal starts Gazebo, the controller and RViz:

```bash
ros2 launch msrr_control algo_sim.launch.py num_modules:=3
```

Or, with Gazebo already running in another terminal:

```bash
# Terminal 1: Gazebo with 3 modules
ros2 launch my_robot_description sim.launch.py num_modules:=3

# Terminal 2: the controller + RViz
ros2 launch msrr_control algo_sim.launch.py gazebo:=false
```

The controller waits until every module has reported a pose, then plans and
runs the assembly. Log line `assembly finished` means done.

## Test: move the docked structure mid-assembly

```bash
ros2 launch msrr_control shift_test.launch.py                       # 20 deg, (0.05, -0.04) m
ros2 launch msrr_control shift_test.launch.py angle:=30 dx:=0.0 dy:=0.08
```

Gazebo, RViz and the controller start as in `algo_sim.launch.py`. When round
`after_round` (default 1) is done, the `shift_test` node moves the root and every
module docked so far as one block in Gazebo (rotate `angle` deg about the root,
then shift by `dx`, `dy` m). `algo_node` logs `structure moved ...: re-anchoring`
and the remaining modules dock onto the moved structure. At `assembly finished`,
`shift_test` prints each module's pose relative to the root next to its target slot.
`gui:=false rviz:=false` runs it without windows.

## Run the assembly on the real modules

Before: hotspot and micro-ROS agent running, modules on (see
`communcation/README.md`), camera, tag map and anchor tags set in
`msrr_localization/config/tag_pose.yaml`.

```bash
# Terminal 1: localization (camera + encoder fusion) and RViz; check the poses
ros2 launch msrr_localization localization.launch.py

# Terminal 2: the assembly (stop with Ctrl+C, localization keeps running)
ros2 launch msrr_control algo_real.launch.py
```

A module whose tag is not seen for `pose_timeout` (0.5 s) is stopped until it
is seen again.

## RViz

`algo_node` publishes `/algo/markers` (`visualization_msgs/MarkerArray`), one
namespace each (they can be switched on and off in RViz):

| Namespace | Shows |
|---|---|
| `modules`, `heading`, `labels` | each module at the pose the controller uses, coloured by phase, with its name and phase |
| `slots` | target slots, coloured by round (root: white) |
| `grid` | navigation grid |
| `routes`, `pre_dock`, `waypoint` | grid route of each module (current round bright), pre-dock point, current waypoint |
| `wheel_dock`, `wheel_dock_points` | wheel-face docking plan p0 -> p1 -> p_f |

Phase colours: grey wait, orange navigate/adjust, yellow approach, purple
wheel_dock, green done, red failed or stale pose.
On the real robot the RViz opened by `localization.launch.py` shows the plan plus
`/tag/markers` (tag poses, grey = predicted, yellow = anchors), the fused poses
`/module_i/fused/odom` and `/tag/debug_image` (camera view with detections).

### Launch arguments

| Launch file | Argument | Default | Meaning |
|---|---|---|---|
| `sim.launch.py` (my_robot_description) | `num_modules` | `3` | modules spawned, in a row along y |
| | `spacing` | `0.3` | distance between modules [m] |
| | `gui` | `true` | `false` = headless Gazebo |
| `algo_sim.launch.py` | `num_modules` | `3` | modules (Gazebo and controller); must fit `connections` |
| | `gazebo` | `true` | `false` = Gazebo already running |
| | `rviz` | `true` | `false` = no RViz |
| | `gui`, `spacing` | | passed to `sim.launch.py` |
| `algo_real.launch.py` | `params` | `config/algo_real.yaml` | `algo_node` parameters (planner only) |
| `localization.launch.py` (msrr_localization) | `config` | `config/tag_pose.yaml` | `tag_pose_node` parameters |
| | `fusion` | `true` | `false` = camera only (then `pose_topic: tag/odom`) |
| | `fusion_config` | `config/fusion.yaml` | `fusion_node` parameters |
| | `rviz` | `true` | `false` = no RViz |
| `teleop.launch.py` | `module` | `module_1` | module to drive by keyboard |
| | `sim` | `true` | `false` = do not start Gazebo (real robot) |
| | `gui`, `num_modules`, `spacing` | | passed to `sim.launch.py` |

Example, headless sim with 3 modules spaced 0.4 m:

```bash
ros2 launch my_robot_description sim.launch.py num_modules:=3 spacing:=0.4 gui:=false
```

### Drive one module by hand

```bash
ros2 launch msrr_control teleop.launch.py module:=module_2 num_modules:=3
```

Opens an xterm window; keep it focused while pressing keys. Do not run it
together with `algo_sim.launch.py` or `algo_real.launch.py` (both publish to the same `cmd_vel` topic).

`teleop.launch.py` has no argument for an arbitrary topic. It only takes
`module:=`, and builds the topic from that:

```
/<module>/diff_drive_controller/cmd_vel_unstamped
```

So `module:=module_3` publishes to `/module_3/diff_drive_controller/cmd_vel_unstamped`.
The other arguments are `sim`, `gui`, `num_modules` and `spacing`.

To publish to any other topic, run teleop directly in a terminal (it needs a TTY)
and remap `cmd_vel`:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/any/topic/you/want
```

### Print the plan without a simulator

```bash
ros2 run msrr_control assembly_planner
```

Prints root slot, slot poses, module-to-slot mapping, rounds and grid routes
for made-up start poses.

## Parameters (`config/algo_sim.yaml` / `config/algo_real.yaml`, node `algo_node`)

The two files differ in `pose_topic` and `pose_timeout`; keep the rest (and the
target shape) in step. Edit the file and rebuild, or override on the command line:

```bash
ros2 run msrr_control algo_node --ros-args --params-file src/msrr_control/config/algo_sim.yaml \
  -p num_modules:=3 -p "connections:=['1,B,0,T','2,B,0,L']" -p use_sim_time:=true
```

| Parameter | Default | Meaning |
|---|---|---|
| `num_modules` | `3` | modules `module_1..module_N` |
| `pose_topic` | sim `ground_truth/odom`, real `tag/odom` | read as `/module_i/<pose_topic>` (`nav_msgs/Odometry`) |
| `pose_timeout` | sim `0.0`, real `0.5` | stop a module whose pose is older than this [s]; `0` = off |
| `world_frame` | `world` | frame of the poses, used for the RViz markers |
| `rate` | `10.0` | control rate [Hz] |
| `max_linear` | `0.049` | top speed [m/s] |
| `max_angular` | `1.0` | top turn rate [rad/s] |
| `goal_tolerance` | `0.01` | pre-dock / wheel-dock position tolerance [m] |
| `dock_tolerance` | `0.002` | how far short of the slot an end (`T`/`B`) dock may stop [m] |
| `approach_lookahead` | `0.05` | `approach` steers out sideways error toward a point this far behind on the slot axis [m] |
| `waypoint_tolerance` | `0.02` | intermediate grid node tolerance [m] |
| `heading_tolerance` | `0.05` | heading tolerance [rad] |
| `module_width` | `0.107` | centre-to-centre distance when docked [m] |
| `grid` | `0.107` | navigation cell size [m]; keep equal to `module_width` |
| `reanchor_distance` | `0.02` | the docked structure may move this far [m] during a round before goals and routes are redone; `0` = off |
| `reanchor_angle` | `0.1` | same, for turning [rad] |
| `connections` | `['1,B,0,T', '2,B,0,L']` | target shape, see below |

### Describing the target shape

Each entry is `'u,cu,v,cv'`: slot `u`, face `cu` docks to slot `v`, face `cv`.
Numbers are slots of the target shape (slot 0 is the root), not robots; the
planner decides which physical module fills which slot. Faces:

| Face | Side | Angle from heading |
|---|---|---|
| `T` | top / front | 0 |
| `L` | left (wheel) | +90 deg |
| `B` | bottom / back | 180 deg |
| `R` | right (wheel) | -90 deg |

The shape must be a connected tree (no loops), with `num_modules - 1` connections.

Example, L shape (default), 3 modules:

```
  [2]
   |
  [0]-[1]
```
```yaml
num_modules: 3
connections: ['1,B,0,T', '2,B,0,L']
```

Example, 4-module line, back of each to front of the previous:

```yaml
num_modules: 4
connections: ['1,B,0,T', '2,B,1,T', '3,B,2,T']
```
(Start with `num_modules:=4` for `algo_sim.launch.py` / `sim.launch.py` as well.)

### Side dock (wheel-face) demo

Modules spawn in a row along y, all facing +x, so they already sit side by
side. A side dock joins a wheel face (`L`/`R`) of the moving module to the
opposite wheel face of its parent. The moving module drives the plan
pivot -> straight -> pivot -> straight along the parent's side.

Two modules, slot 1's left face to slot 0's right face:

```
  [0] [1]      (from above, modules face up; slot 1 ends on the right of slot 0)
```
```bash
# Terminal 1
ros2 launch my_robot_description sim.launch.py num_modules:=2
# Terminal 2 (run the node directly to set the shape from the command line)
ros2 run msrr_control algo_node --ros-args --params-file src/msrr_control/config/algo_sim.yaml \
  -p num_modules:=2 -p "connections:=['1,L,0,R']" -p use_sim_time:=true
```

Three modules, one docked on each side of the middle one:

```yaml
num_modules: 3
connections: ['1,L,0,R', '2,R,0,L']
```
```bash
ros2 launch my_robot_description sim.launch.py num_modules:=3 spacing:=0.3
# then algo_sim.launch.py gazebo:=false with the yaml above, or algo_node with -p as before
```

Watch the log for `module_N docked` (or `docked but wheel angle off by ...` if
the final wheel angle is outside tolerance). `module_N wheel dock failed: no
clear docking plan` means the module started too close to the parent to pivot
safely; start it farther away.

## Topics

| Direction | Topic | Type |
|---|---|---|
| in | `/module_i/ground_truth/odom` (sim) or `/module_i/tag/odom` (real) | `nav_msgs/Odometry` |
| in | `/module_i/joint_states` (sim only for now; needed for wheel-face docking) | `sensor_msgs/JointState` |
| out | `/module_i/diff_drive_controller/cmd_vel_unstamped` | `geometry_msgs/Twist` |
| out | `/algo/markers` | `visualization_msgs/MarkerArray` |

## How it works

1. Plan: pick root slot, assign modules to slots, split docking into rounds, plan grid routes (`assembly.py`, `navigation.py`, `topology.py`).
2. Each moving module in a round: `navigate` to the pre-dock point, then
   - end docking (`T`/`B`): `adjust` heading, `approach` straight in;
   - wheel-face docking (`L`/`R`): `wheel_dock` = pivot, straight, pivot, straight (`wheel_dock_plan.py` plans, `wheel_dock.py` runs it).
3. Goals follow the structure: slots and pre-dock points are stored in the root's frame.
   At the start of each round that frame is fitted to the live poses of the root and
   every module docked so far, and the round's routes are planned from where the
   moving modules are now. If the structure is pushed more than `reanchor_distance` /
   `reanchor_angle` mid-round, goals and routes are redone (log `structure moved ...`).
4. Moving modules do not avoid each other yet.

## Tests

```bash
cd ros2_ws/src/msrr_control
python -m pytest test/test_wheel_dock.py test/test_assembly_planner.py test/test_navigation.py \n  test/test_replan.py test/test_anchor.py
```
