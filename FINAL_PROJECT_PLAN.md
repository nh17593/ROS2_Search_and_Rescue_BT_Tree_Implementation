# Two-Robot Search-and-Rescue Final Project Plan

> **Implementation note:** the completed project uses the local
> `known_pose_map_merger.py` instead of `multirobot_map_merge`. It applies the same
> known-initial-pose strategy, removes an external runtime dependency, and exposes the
> occupancy fusion algorithm for the oral defense. Mentions of the external package
> below document the original planning decision; `README.md` describes the final code.

## 1. Baseline and scope

Use the submitted GitHub `main` branch at commit
`ac35e804f9290d0c2c6e2b8cce3f91c4c0cc4b67` as the midterm baseline.
That version contains the working single-robot components that should be retained:

- the Gazebo house world and human actor;
- the YOLOX/OpenCV victim detector;
- SLAM Toolbox, Nav2, and frontier-exploration parameter sets;
- the priority/cancellation ideas in `sub.py`;
- the `project_status` interface package.

The unsubmitted local `test_env.launch.py`, `goal_publisher.py`, benchmark tools, and
non-coverage configuration files are not part of the baseline. They may be used only
as references when creating new final-project files.

Assignment 4 contributes design ideas, not reusable ROS code. Its useful patterns are:

- a scout detects and publishes a victim report;
- a second robot receives the report and changes its mission;
- communication operations are non-blocking;
- long-running navigation is stateful;
- urgent work preempts ordinary exploration.

The final project changes this from asymmetric Scout/Medic roles to two symmetric
searchers. Either robot can become the finder; the other becomes the responder.

## 2. Recommended system architecture

Run one Gazebo world and two TurtleBot3 Waffles. Give every robot a ROS namespace
and unique TF frames.

| Concern | Robot 1 | Robot 2 | Shared |
|---|---|---|---|
| Namespace | `/robot1` | `/robot2` | `/mission` |
| Base frame | `robot1/base_footprint` | `robot2/base_footprint` | `map` |
| Odom frame | `robot1/odom` | `robot2/odom` | |
| Local SLAM frame | `robot1/map` | `robot2/map` | merged `map` |
| Laser | `/robot1/scan` | `/robot2/scan` | |
| Camera | `/robot1/camera/*` | `/robot2/camera/*` | |
| Nav2 action | `/robot1/navigate_to_pose` | `/robot2/navigate_to_pose` | |
| Local map | `/robot1/map` | `/robot2/map` | merged `/map` |
| BT node | `/robot1/search_rescue_bt` | `/robot2/search_rescue_bt` | |

Each robot runs its own SLAM Toolbox, Nav2, frontier explorer, detector, and
`py_trees_ros` tree. `multirobot_map_merge` merges the two local occupancy grids.
Because the simulation spawn poses are known, use known-initial-pose merging; it is
more deterministic than feature-based map alignment and avoids wasting the five-minute
mission timeout on map-registration failures.

The required TF paths are:

```text
map -> robot1/map -> robot1/odom -> robot1/base_footprint -> robot1 sensors
map -> robot2/map -> robot2/odom -> robot2/base_footprint -> robot2 sensors
```

Publish only one transform for every parent/child pair. In particular, each SLAM
Toolbox instance owns its local `robotN/map -> robotN/odom` transform. Static
transforms derived from the known Gazebo spawn poses connect shared `map` to each
local map frame. No node should also publish `map -> robotN/odom`.

Nav2 global costmaps consume the merged `/map`, while each local costmap consumes
only its robot's laser scan. This lets either robot navigate to a victim location
reported in the shared `map` frame.

## 3. Exploration strategy

Do not let two independent greedy explorers repeatedly choose the same frontier.
Add a small map-partition node that publishes two exploration-only views of the
merged map:

- Robot 1 explores one half of the house.
- Robot 2 explores the complementary half.
- A configurable overlap band keeps doorways and the partition boundary reachable.
- Nav2 still plans on the complete merged map, so the responder may cross the split
  after a victim report.

Start with a fixed split along the house's longest axis because it is simple,
deterministic, and defensible. Use benchmark runs to select the axis and split value.
If time remains, replace the fixed split with frontier reservation: publish selected
frontiers and reject a candidate already reserved by the peer within a configurable
radius.

## 4. Robot behaviors

The two trees share the same structure but use different parameters:

- **Robot 1 behavior:** explore sector A; use approach slot A near the victim.
- **Robot 2 behavior:** explore sector B; use approach slot B near the victim.

The root must be a reactive priority selector so a victim report preempts exploration.

```text
ReactiveSelector: Search and Rescue
├── Sequence: Mission already complete
│   └── BothRobotsConfirmed
├── Sequence: Handle known victim
│   ├── VictimLocationKnown
│   ├── StopFrontierExploration
│   ├── SelectSafeApproachPose
│   ├── NavigateToApproachPose
│   ├── PublishArrival
│   └── WaitForPeerArrival
├── Sequence: Announce local detection
│   ├── LocalVictimDetected
│   └── PublishVictimReport
└── MaintainAssignedExploration
```

Important status rules:

- Conditions return `SUCCESS` or `FAILURE`; actions that are still working return
  `RUNNING`.
- `MaintainAssignedExploration` returns `RUNNING`, keeping normal search active.
- A newly received report sets the blackboard immediately. On the next tick, the
  higher-priority victim branch stops exploration and cancels any outstanding
  frontier Nav2 goal.
- `NavigateToApproachPose.terminate()` cancels its Nav2 goal so tree preemption does
  not leave an uncontrolled action running.
- Publishing a report or arrival must not block the tree.
- All shared mission topics use reliable, transient-local QoS so a late subscriber
  receives the latest report.

`SelectSafeApproachPose` should not send both robots to the exact victim coordinate.
Sample free cells on a ring 1.0-1.5 m from the reported point. Robot 1 and Robot 2
prefer opposite approach slots. Fall back to the nearest free sample. Both final base
poses must be no more than 2.0 m from the victim.

### Report arbitration

Normally the first detector becomes the finder. If both robots report nearly
simultaneously, both trees must deterministically choose the same canonical report:

1. prefer the earlier ROS timestamp;
2. if timestamps are equal, prefer the lexicographically smaller robot ID;
3. accept a later refinement only if it belongs to the same mission and is within a
   configured consistency radius of the original report.

This prevents the robots from navigating toward different estimates.

## 5. ROS interfaces

Add these messages to `project_status`:

```text
# VictimReport.msg
std_msgs/Header header             # frame_id must be map
string mission_id
string reporter_id
geometry_msgs/Point position
float32 confidence

# RobotArrival.msg
std_msgs/Header header             # frame_id must be map
string mission_id
string robot_id
geometry_msgs/Point robot_position
float32 distance_to_victim

# MissionResult.msg
std_msgs/Header header
string mission_id
bool victim_found
bool robot1_nearby
bool robot2_nearby
bool confirmed
float32 detection_time_sec
float32 confirmation_time_sec
```

Use these topics:

| Topic | Type | Publisher | Subscribers |
|---|---|---|---|
| `/robotN/victim_detection` | `VictimReport` | detector | local BT |
| `/mission/victim_report` | `VictimReport` | either BT | both BTs, monitor |
| `/mission/arrival` | `RobotArrival` | both BTs | both BTs, monitor |
| `/mission/result` | `MissionResult` | monitor | RViz/test tooling |

The existing `Status.msg` can remain for backward compatibility, but it should not
drive the final-project tree.

## 6. Victim detector changes

Refactor the submitted `human_detector.py`; do not rewrite the YOLOX inference code.

- Add parameters: `robot_id`, `global_frame`, `camera_frame`, `image_topic`,
  `camera_info_topic`, `confidence_threshold`, `confirm_frames`, and
  `consistency_radius`.
- Remove hard-coded `map` and `camera_rgb_optical_frame` strings.
- Publish a stamped `VictimReport`, not an unstamped `geometry_msgs/Point`.
- Require consecutive detections to form a spatially consistent cluster before
  publishing. The submitted detector averages five detections but does not reject a
  moving/outlier cluster.
- Keep the ground-plane ray intersection, marker, and optional display.
- Publish the marker in the configured shared frame with a unique namespace and ID.
- Keep detection independent for both robots; do not use the known actor coordinate
  in mission logic.

## 7. Files to add or change

### Add

```text
midterm/launch/final_project.launch.py
midterm/launch/spawn_namespaced_robot.launch.py
midterm/config/robot1_slam.yaml
midterm/config/robot2_slam.yaml
midterm/config/robot1_nav2.yaml
midterm/config/robot2_nav2.yaml
midterm/config/robot1_frontier.yaml
midterm/config/robot2_frontier.yaml
midterm/config/map_merge.yaml
midterm/config/mission.yaml
midterm/rviz/two_robot_rescue.rviz

midterm/midterm/search_rescue_bt.py
midterm/midterm/bt/__init__.py
midterm/midterm/bt/conditions.py
midterm/midterm/bt/exploration.py
midterm/midterm/bt/navigation.py
midterm/midterm/bt/coordination.py
midterm/midterm/exploration_partitioner.py
midterm/midterm/mission_monitor.py

project_status/msg/VictimReport.msg
project_status/msg/RobotArrival.msg
project_status/msg/MissionResult.msg

midterm/test/test_tree_structure.py
midterm/test/test_report_arbitration.py
midterm/test/test_approach_selection.py
midterm/test/test_success_threshold.py
tools/run_trials.py
```

### Modify

```text
midterm/midterm/human_detector.py
midterm/setup.py
midterm/package.xml
project_status/CMakeLists.txt
project_status/package.xml
run.sh
readme.md
```

### Retire from the launched system

`midterm/midterm/sub.py` is a hand-coded state machine. Keep it in git history or a
`legacy/` folder for comparison, but remove its console entry point and do not launch
it. Running both `sub.py` and the BT would create competing exploration and Nav2
commands.

## 8. Responsibilities by file

- `final_project.launch.py`: Gazebo, two robots, static global/local-map transforms,
  two SLAM instances, map merge, two Nav2 stacks, two explorers, two detectors, two
  BTs, partitioner, monitor, and optional RViz.
- `spawn_namespaced_robot.launch.py`: unique Gazebo entity, ROS namespace, TF prefix,
  odom/base/laser/camera frame names, and namespaced plugin topics. Build on the
  TurtleBot3 Humble multi-robot launch pattern and never modify files under `/opt`.
- `search_rescue_bt.py`: construct and tick a
  `py_trees_ros.trees.BehaviourTree`; own the ROS subscriptions that update its local
  blackboard; expose tick rate and robot-specific parameters.
- `conditions.py`: victim-known, local-detection, peer-arrived, and mission-complete
  conditions.
- `exploration.py`: start/stop frontier service actions and idempotent exploration
  state.
- `navigation.py`: Nav2 action client, safe approach selection, feedback, timeout,
  retry, and cancellation.
- `coordination.py`: canonical report selection plus report/arrival publishers.
- `exploration_partitioner.py`: create the two complementary exploration maps.
- `mission_monitor.py`: independent success measurement and timing; it must not
  control either robot.
- `run_trials.py`: reset Gazebo and run repeated trials, recording time-to-detection,
  time-to-confirmation, success/failure, and minimum final distances.

## 9. Implementation order and acceptance gates

### Milestone 1: two robots and TF isolation

Launch Gazebo with both stationary robots. Verify:

```bash
ros2 topic list | grep -E '^/robot[12]/(scan|odom|camera)'
ros2 run tf2_tools view_frames
ros2 topic echo --once /robot1/scan
ros2 topic echo --once /robot2/scan
```

Gate: no unprefixed `base_link`, `base_footprint`, `odom`, camera, or scan frame from
either robot, and no TF frame has two publishers.

### Milestone 2: local SLAM and merged map

Run both SLAM nodes, known-pose map merge, and the static shared/local map transforms.

Gate: `/robot1/map`, `/robot2/map`, and `/map` update; both robot base frames transform
to shared `map`; walls from the two maps overlap rather than appearing duplicated.

### Milestone 3: independent navigation

Start two namespaced Nav2 stacks and send distinct manual goals concurrently.

Gate: each action moves only its intended robot and both global costmaps use `/map`.

### Milestone 4: coordinated exploration

Start the two frontier explorers with complementary exploration maps.

Gate: robots select different sectors, do not repeatedly pursue the same frontier,
and can still cross sectors when given a manual Nav2 goal.

### Milestone 5: dual vision

Start both detector instances and validate their camera topics and transforms.

Gate: either robot can publish a victim position in shared `map`, with five consistent
frames and no use of ground-truth actor coordinates.

### Milestone 6: Behavior Trees and communication

Start both `py_trees_ros` nodes and inspect them with the tree watcher/viewer.

Gate: exploration runs while no report exists; a local or peer report preempts it;
both current frontier goals are canceled; both robots navigate to distinct valid
approach points; both publish arrival.

### Milestone 7: success and performance

The independent monitor succeeds only when both robot base positions are within
2.0 m of the victim. Add a 300 s timeout.

Gate: at least ten repeatable trials with recorded results. Report median, worst-case,
and success rate, not only the best run.

## 10. Test matrix

| Test | Expected outcome |
|---|---|
| Robot 1 sees victim first | Robot 1 reports; Robot 2 abandons exploration and responds |
| Robot 2 sees victim first | Symmetric result |
| Simultaneous reports | Both choose the same canonical report |
| Report published before peer BT starts | Peer receives transient-local report |
| Nav goal active when report arrives | Goal is canceled before victim approach starts |
| One approach cell occupied | Planner chooses another ring sample |
| Explorer service unavailable briefly | BT remains alive and retries with bounded backoff |
| One local map temporarily absent | Other robot continues; merge recovers when map returns |
| False detection outlier | Consistency filter rejects it |
| Both within 1.99 m | Mission confirmed |
| Either robot at 2.01 m | Mission not confirmed |
| Mission reaches 300 s | Timeout result is published and logged |

## 11. Performance experiments

Measure changes against a simple baseline where both explorers run without sector
partitioning.

1. Run at least ten trials with independent greedy exploration.
2. Run the same starts and victim pose with sector partitioning.
3. Compare detection time, response travel time, confirmation time, duplicated
   explored area, and success rate.
4. Tune only documented parameters: spawn separation, partition axis/value, overlap,
   frontier weights, detector confirmation count, BT tick rate, Nav2 speed, and
   approach radius.
5. Preserve collision checking and the 2 m criterion; do not claim improvement by
   weakening success checks.

## 12. Main risks

- **Frame collision:** absolute names in the submitted YAML will silently combine
  robot data. Replace every absolute per-robot topic and frame.
- **Map/TF mismatch:** a merged occupancy grid alone is not enough; Nav2 also needs a
  valid shared-map-to-base TF chain for each robot.
- **Competing controllers:** do not run `sub.py`, frontier navigation, and a BT Nav2
  goal without explicit start/stop/cancel ownership.
- **Detector geometry:** YOLO identifies the person in image space; the reported map
  position depends on camera calibration and the ground-plane assumption. Validate
  localization error before tuning exploration.
- **Robot convergence collision:** distinct approach slots are necessary even though
  both robots share the same victim target.
- **Map-merge package compatibility:** pin and document the tested Humble commit.
  Test known-pose merging before building BT code on top of it.

## 13. Definition of done

The project is complete when one command launches the house world and both robots;
both robots build and merge maps, explore distinct regions, and run visible
`py_trees_ros` trees; either camera can detect and announce the victim; the peer
preempts exploration and responds; and an independent monitor records both robot
base frames within 2.0 m of the victim before 300 seconds.
