# Two-Robot Search and Rescue Final Project

This is a separate ROS 2 Humble workspace for the final project. It preserves the
submitted midterm checkout at `/home/nhazard/robotics-midterm` and builds on its
house world, YOLOX person detector, and navigation tuning. The final system launches
two TurtleBot3 Waffles, explores complementary areas, lets either robot report a
victim, and sends both robots to collision-free poses within 2 m of the report.

The Python package is still named `midterm` so existing imports and assets remain
compatible. The repository/workspace is separate; a ROS package name does not have
to match its parent folder.

## Build and run

Install ROS dependencies once on an Ubuntu 22.04 ROS Humble machine:

```bash
cd /home/nhazard/robotics-final-project
./install_dependencies.sh
```

The installer also downloads the 35.9 MB Apache-2.0 YOLOX detector from the
official OpenCV Zoo location and verifies SHA-256
`c5c2d13e59ae883e6af3b45daea64af4833a4951c92d116ec270d9ddbe998063`.
The generated model file is intentionally excluded from Git history.

Build and launch:

```bash
cd /home/nhazard/robotics-final-project/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
cd ..
./run.sh
```

Disable RViz on a slower machine with `./run.sh use_rviz:=false`. The launcher sets
the model to Waffle, starts the supplied house/human world, spawns both robots, and
uses simulation time everywhere. The mission monitor now ends the complete launch
automatically after success or the 300-second simulation-time limit; Ctrl-C is only
needed when stopping a run early.

## What runs

```text
Gazebo house + human
  ├─ /robot1: Waffle, SLAM, Nav2, frontier explorer, vision, BT
  └─ /robot2: Waffle, SLAM, Nav2, frontier explorer, vision, BT

/robot1/map ─┐
             ├─ known_pose_map_merger ──> /map ──> Nav2
/robot2/map ─┘                         │       └─> exploration_partitioner
                                      │           ├─ /robot1/exploration_map
                                      │           └─ /robot2/exploration_map
                                      └─> /mission/merged_map ──> response BTs

either detector ──> local BT ──> /mission/victim_report
both BTs ───────────────────────> /mission/arrival
independent mission monitor ───> /mission/result
```

Each robot runs the same behavior implementation. Parameters give Robot 1 the left
sector and first approach angle, while Robot 2 receives the right sector and the
opposite approach angle. Symmetric code means either robot can be the finder.

## Algorithm summary

1. Each robot builds a namespaced SLAM map while a known-pose merger transforms both
   occupancy grids into the common `map` frame.
2. The merged grid is divided into complementary exploration sectors. Robot 1 searches
   the western sector and Robot 2 searches the eastern sector using frontier goals and
   Nav2. Separate starting rooms and a narrow overlap reduce duplicated work.
3. Each camera runs YOLOX person detection. A clustered detection is projected onto
   the ground plane using the image-time camera transform and published as a typed,
   reliable, transient-local victim report.
4. A reactive PyTrees selector gives a victim report priority over exploration. Both
   robots stop their explorers, choose distinct collision-checked approach poses, and
   send cancellable Nav2 goals. A failed response temporarily resumes mapping before
   retrying.
5. An independent monitor evaluates both current robot TF poses. The mission succeeds
   only when both robots are simultaneously within the inclusive 2.0 m threshold, and
   otherwise terminates at 300 simulated seconds.

## Behavior Tree

The root is a memoryless Selector, so it reevaluates priority on every 5 Hz tick:

```text
Selector: Search and rescue (reactive priority)
├── Sequence: Mission already complete
│   └── Both robots confirmed
├── Sequence: Handle known victim
│   ├── Victim location known
│   ├── Response retry ready
│   ├── Stop frontier exploration
│   ├── Select safe approach pose
│   ├── Navigate to approach pose
│   ├── Publish arrival
│   └── Wait for peer arrival
├── Sequence: Announce local detection
│   ├── Local victim detected
│   └── Publish victim report
└── Maintain assigned exploration
```

Why a reactive Selector: victim response is more urgent than exploration. A report
causes the higher-priority victim branch to run on the next tick. PyTrees invalidates
the old lower-priority branch, and the navigation leaf's `terminate()` cancels an
active Nav2 goal. That prevents a stale command from continuing after the tree changes
its mind.

Why the victim Sequence uses memory: after a step succeeds, the tree resumes at the
running navigation/wait step instead of reissuing stop and selection commands every
tick. Conditions return only success/failure; asynchronous services and actions
return `RUNNING` while work is pending.

If no approach exists or Nav2 cannot reach one, the failed point is excluded and the
BT sets an eight-second retry cooldown. During that interval the high-priority victim
sequence fails at `Response retry ready`, so the root Selector runs `Maintain assigned
exploration`. When the cooldown expires, the tree stops exploration before making the
next rescue attempt. This guarantees that the explorer and rescue action never own
Nav2 simultaneously while still allowing SLAM to reveal a doorway or connecting path.

### Behavior Tree diagrams

Both robots use the same tree structure so either robot can become the finder or the
responder. Their `robot_id`, TF frames, exploration sectors, and first approach angles
are parameters rather than separate control algorithms.

#### Robot 1

![Robot 1 search-and-rescue Behavior Tree](docs/images/robot1_bt.svg)

#### Robot 2

![Robot 2 search-and-rescue Behavior Tree](docs/images/robot2_bt.svg)

The editable Graphviz sources are
[`docs/bt_robot1.dot`](docs/bt_robot1.dot) and
[`docs/bt_robot2.dot`](docs/bt_robot2.dot).

## Exploration strategy

`exploration_partitioner.py` copies the merged occupancy grid and masks the peer's
half as occupied. Robot 1 keeps cells with `x <= split + overlap`; Robot 2 keeps cells
with `x >= split - overlap`. The default split is `x=-1.75` with only 0.20 m of
overlap. Robot 1 starts in the western room at `(-3.5, 3.5)`, while Robot 2 starts
in the large eastern room at `(6.3, 1.8)`. Both coordinates are clear of furniture
and walls. Starting in separate rooms exposes different initial frontiers and removes
the shared upper-room doorway as an immediate source of contention.

This fixed spatial decomposition is deliberate:

- it stops both greedy explorers from repeatedly choosing the same frontier;
- its behavior and worst case are easy to explain and reproduce;
- overlap preserves frontiers at doors or on the split boundary;
- only the explorer sees the masked map; Nav2 uses the full merged `/map`, so a
  responder can cross the boundary after a victim report.

The split remains exclusive throughout exploration. Each explorer publishes
`exploration_complete` when its assigned sector has no remaining frontier, after
which that robot waits for a victim report. Cross-sector work stealing is disabled:
the 15:29 run showed the early finisher entering the peer's still-active sector, after
which both robots selected the same corridor goals and blocked one another. The
higher-priority rescue BT still activates immediately when either robot reports a
victim, so an idle robot remains available for confirmation.

Both local and global costmap inflation radii are 0.55 m. With the earlier 1.0 m
radius, another Waffle's laser return effectively closed a narrow corridor. A 0.55 m
radius still exceeds the 0.22 m robot radius while leaving usable passage clearance.

Suppressed frontiers are reconsidered after 30 s instead of the upstream 90 s default.
The November 26 run showed Robot 2 waiting for nearly the full 90-second suppression
window while Robot 1 had already completed its sector, which consumed most of the
five-minute budget without useful motion.

`frontier_exploration_ros2` is vendored under `ros2_ws/src` at commit `0d61180`, so
this workspace does not depend on the midterm folder. Its control service lets the BT
start and stop exploration without blocking.

## Mapping and TF choice

Frames are unique per robot:

```text
map -> robot1/map -> robot1/odom -> robot1/base_footprint -> robot1 sensors
map -> robot2/map -> robot2/odom -> robot2/base_footprint -> robot2 sensors
```

`spawn_namespaced_robot.launch.py` starts from the stock Waffle SDF, prefixes every
sensor/odometry frame, adds the otherwise omitted camera optical frame, and applies a
ROS namespace. Robot State Publisher receives the same frame prefix. This avoids the
multi-robot bug where both robots publish `odom` or `base_link`.

The generated SDF explicitly selects encoder odometry. That makes each robot's local
`odom` start at zero; the known spawn translation is then represented exactly once by
the `map -> robotN/map` anchor instead of being double-counted by world odometry.

`known_pose_map_merger.py` merges the two local grids using exact Gazebo spawn
transforms. For every known local cell it converts the cell center through the local
map origin, applies the robot's known translation/yaw, allocates a global grid enclosing
both maps, and combines evidence with maximum occupancy. Therefore an occupied
observation is not overwritten by a free observation.

The merger publishes identical grids on `/map` for Nav2 and
`/mission/merged_map` for the response BTs. The dedicated response topic is
intentional: the per-robot SLAM launch remaps `/map`, and a BT that subscribes
directly to that name can accidentally receive only its own incomplete local map.
Both BTs now choose victim approach poses from the same unmasked merged grid.

Known-pose merging is appropriate because launch controls initial poses. It is faster
and more deterministic than feature registration during a five-minute assessment.
If spawn coordinates change, update the spawn arguments, static map anchors, and
`config/map_merge.yaml` together.

The stock TurtleBot3 house visually contains a doorway on the east wall of the room
holding the midterm victim, but its collision model places a 0.5 m sill continuously
across that opening. The November 25 run proved the room was unreachable: Robot 2
detected the victim through the wall while SLAM could not map a free approach cell.
At launch, `prepare_accessible_house()` copies the stock model to `/tmp` and splits
that sill around a 1 m doorway. It changes neither the victim coordinate nor the rest
of the house, and it leaves the installed TurtleBot package untouched. Both robots
start in separate accessible western and eastern rooms instead of placing a robot
against the exterior side of the centre wall.

SLAM Toolbox owns `robotN/map -> robotN/odom`. Gazebo owns odometry to the base. The
launch file publishes only the shared-map anchors. One owner per TF edge prevents
jumps from competing transform publishers.

TF topics are also namespaced (`/robotN/tf` and `/robotN/tf_static`) so each Nav2
stack receives only its robot's dynamic transforms. Frame IDs remain globally unique.
`tf_aggregator.py` copies both namespaced streams onto the standard global `/tf` and
`/tf_static` topics. This does not change any transform or feed data back into Nav2;
it gives RViz and `tf2_echo` one complete view of both uniquely named trees. The
mission monitor also inserts both input streams into its own evaluation buffer so its
success measurement remains independent of the visualization relay.
The relay accepts best-effort robot TF input and publishes reliable global `/tf`,
matching RViz Humble's requested QoS. The RViz RobotModel displays use reliable,
transient-local robot-description topics so a late-starting RViz receives both URDFs.

SLAM Toolbox normally publishes an absolute `/map` topic even when its node is placed
in a namespace. The launch file applies map remaps *only inside each SLAM include*:
Robot 1 publishes `/robot1/map`, Robot 2 publishes `/robot2/map`, and the known-pose
merger is the sole publisher of `/map`. Scoping matters because Nav2 must continue to
subscribe to the merged global topic. The merger logs when each local map arrives,
logs the first merged-grid size, and warns after ten simulation seconds if an input is
missing. These messages make a map wiring failure visible immediately.

## Victim detection

`human_detector.py` retains the midterm's OpenCV/YOLOX inference and ground-plane ray
intersection. The bottom center of a person box becomes a camera ray; TF converts the
ray into `map`; intersection with `z=0` estimates the person's ground position.

Final-project changes are:

- topics, IDs, frames, threshold, confirmation count, and consistency radius are
  parameters rather than hard-coded values;
- the report is stamped and identifies robot and mission;
- localization snapshots the latest common camera transform before inference, then
  prefers an exact image-timestamp lookup after inference;
- if SLAM's `map -> odom` update is slightly behind the image, the detector may use
  that pre-inference snapshot only when it is within 1.0 s of the image. It never
  uses a post-inference pose, avoiding dropped detections and metre-scale motion error;
- five consecutive detections must cluster within 0.6 m; an outlier clears the cluster;
- the best-confidence located person is used if several boxes exist;
- output is `VictimReport`, not an unstamped Point;
- mission code never reads the ground-truth Gazebo actor coordinate.

The generated robot SDF reduces each camera from the stock 1920x1080 at 30 Hz to
640x480 at 5 Hz. YOLOX already resizes to a 640-pixel input, so the larger source did
not add detector detail but cost substantial Gazebo rendering and image-copy time.
The detector also enforces a configurable `max_inference_hz` (5 Hz by default).

The flat-ground assumption is reasonable for an upright person in this house, but is
a localization-error source. Approach radii no larger than 1.2 m leave 0.8 m of
localization-error margin inside the 2 m requirement.

The one-second fallback bound is also a safety decision. At the configured maximum
0.5 m/s navigation speed, its worst motion-only discrepancy is 0.5 m; combined with
the 1.2 m outer approach radius, that remains below 2 m. The independent monitor
still uses current robot TF and is the final authority: both measured distances must
be `<= 2.0 m` simultaneously before the launch can report mission success.

## Coordination policy

Mission topics use reliable, transient-local QoS. Reliable delivery matters for the
single report; transient-local durability lets a late BT receive the last report.

For simultaneous detections, both robots use the same arbitration:

1. reject another mission ID;
2. reject a candidate over 1 m from the accepted estimate;
3. choose the earlier ROS timestamp;
4. break an exact tie with lexicographically smaller robot ID.

This total ordering avoids split-brain behavior. The pure function lives in
`bt/algorithms.py` and is unit tested.

## Safe approach selection

Robots do not target the person's exact coordinate. The algorithm samples 16 angles
on rings of radius 1.0, 1.2, then 0.75 m. Its first pass rejects a sample if its map
cell is unknown or occupied, or if any cell within 0.3 m is unsafe. If vision sees the
victim through the doorway before SLAM maps that floor, a second pass permits unknown
cells but still rejects every known occupied cell. Navfn is configured with
`allow_unknown: true`; live lidar and the local costmap remain collision guards.
Robot 1 starts at angle 0, Robot 2 at pi, and each goal faces the victim.

Approach selection reads the complete merged `/map`. Only the frontier explorer reads
the sector-masked `exploration_map`; otherwise Robot 1 would interpret every victim
point in Robot 2's sector as an obstacle and could never answer the call.

Nominal goals are opposite, reducing convergence collisions, and every radius is
within 2 m. If navigation ends but measured TF distance exceeds 2 m, `PublishArrival`
refuses to claim arrival and forces reselection.

## Independent success measurement

`mission_monitor.py` never commands a robot. After the first report it checks TF at
5 Hz and succeeds only when both base distances are `<= 2.0 m`. At 300 seconds it
publishes a timeout. This prevents a robot from declaring success merely because Nav2
reported its own goal complete.

After publishing the latched result, the monitor waits one wall-clock second and exits
with code zero. Wall time is intentional: the earlier simulation-time timer logged the
300-second timeout but never fired after the terminal event. An `OnProcessExit` launch
handler then shuts down the entire simulation.

`MissionResult` records victim found, each robot's threshold result, confirmation,
timeout, detection time, and total time. It is latched for late subscribers.

## ROS interfaces

| Topic | Type | Purpose |
|---|---|---|
| `/robotN/victim_detection` | `VictimReport` | detector to local BT |
| `/mission/victim_report` | `VictimReport` | canonical shared target |
| `/mission/arrival` | `RobotArrival` | measured robot arrival |
| `/mission/result` | `MissionResult` | independent assessment |
| `/robotN/exploration_map` | `OccupancyGrid` | partitioned explorer input |
| `/map` | `OccupancyGrid` | full merged Nav2 map |
| `/mission/merged_map` | `OccupancyGrid` | unambiguous full map for both response BTs |

The old `Status.msg` remains for compatibility. The old `sub.py` state machine is not
installed or launched, because it would compete with the BT for explorer/Nav2 control.

## Sources and attribution

The project uses or builds on the following software and course work:

- The group’s submitted midterm code, based on
  [E-Mund/robotics-midterm](https://github.com/E-Mund/robotics-midterm), supplied the
  original house world, human actor, Waffle integration, and YOLOX detector pipeline.
- The course Assignment 4 search-and-rescue Behavior Tree implementation supplied the
  starting BT concepts. The final project replaces that single-robot exercise with
  two namespaced trees, exploration control, typed coordination, map merging, retries,
  and independent success measurement.
- [ROS 2 Humble](https://docs.ros.org/en/humble/),
  [Navigation2](https://navigation.ros.org/), and
  [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox) provide middleware,
  navigation, costmaps, planners, controllers, and online mapping.
- [py_trees](https://py-trees.readthedocs.io/) and
  [py_trees_ros](https://py-trees-ros.readthedocs.io/) provide Behavior Tree
  composites, lifecycle integration, and ROS 2 execution.
- [TurtleBot3 Simulations](https://github.com/ROBOTIS-GIT/turtlebot3_simulations)
  provides the Waffle model and stock house used by Gazebo Classic.
- [frontier_exploration_ros2](https://github.com/mertgulerx/frontier_exploration_ros2),
  vendored under `ros2_ws/src` from commit `0d61180`, provides frontier extraction,
  suppression, goal dispatch, and the exploration control service. Its Apache-2.0
  license and citation metadata remain in the vendored package.
- The detector weights are the Apache-2.0
  [OpenCV Zoo YOLOX model](https://github.com/opencv/opencv_zoo/tree/main/models/object_detection_yolox).
  The installer downloads the model and verifies its file digest.
- OpenAI Codex was used as an AI-assisted development tool for code generation,
  debugging, log analysis, testing, and documentation. The students remain responsible
  for understanding and defending the algorithms, code, and experimental results.

Package licenses are retained in the relevant source directories. Project-specific
coordination, map fusion, TF aggregation, Behavior Tree leaves, detector fallback,
mission monitoring, launch integration, tuning, and tests are documented in this
README and `FINAL_PROJECT_PLAN.md`.

## File guide

- `launch/final_project.launch.py`: Gazebo, robots, SLAM, Nav2, explorers, vision,
  BTs, merger, partitioner, monitor, and RViz.
- `launch/spawn_namespaced_robot.launch.py`: namespaced Waffle SDF and matching TF.
- `search_rescue_bt.py`: subscriptions, tree construction, setup, and 5 Hz tick.
- `bt/conditions.py`: read-only conditions.
- `bt/exploration.py`: asynchronous explorer service actions.
- `bt/navigation.py`: safe pose selection and cancellable Nav2 action.
- `bt/coordination.py`: report/arrival publishing and peer wait.
- `bt/algorithms.py`: deterministic ROS-independent policies.
- `known_pose_map_merger.py`: known-transform occupancy fusion.
- `exploration_partitioner.py`: complementary exploration maps.
- `mission_monitor.py`: distance and timeout assessment.
- `tf_aggregator.py`: namespaced-to-global TF relay for RViz and diagnostics.
- `human_detector.py`: YOLOX and consistent stamped localization.
- `project_status/msg`: typed coordination/result interfaces.
- `tools/run_trials.py`: repeated fresh launches and CSV results.

## Tests and evidence

```bash
cd /home/nhazard/robotics-final-project
PYTHONPATH=ros2_ws/src/midterm python3 -m pytest -q ros2_ws/src/midterm/test
```

Tests cover earlier-report selection, tie-breaking, outlier/mission rejection,
opposite free approach poses, obstacle fallback, no-free-sample handling,
complementary partition calculations, retry cooldown timing, bounded transform
fallback, and the inclusive 2.00 m boundary. The partition helper still supports
reversing ownership, but runtime work stealing is deliberately disabled.
Current result: **15 passed**.

Run ten trials:

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
python3 tools/run_trials.py --trials 10 --output trial_results.csv
```

For the report, compare partitioning against a baseline where both explorers receive
`/map`. Report median/worst confirmation time and success rate, not only the best run.

Useful checks:

```bash
ros2 topic list | grep -E '^/robot[12]/(scan|odom|camera|map)'
ros2 topic echo --once /mission/victim_report
ros2 topic echo --once /mission/result
ros2 run tf2_ros tf2_echo map robot1/base_footprint
ros2 run tf2_ros tf2_echo map robot2/base_footprint
```

For map wiring, the expected result is one merger publisher on `/map` and one SLAM
publisher on each local topic:

```bash
ros2 topic info /map --verbose
ros2 topic echo /robot1/map --field info --once
ros2 topic echo /robot2/map --field info --once
ros2 topic echo /map --field info --once
```

## Runtime fixes from the first full trial

The first full run reached the 300-second timeout with infinite robot-to-victim
distances. Its logs showed that both SLAM nodes were publishing local grids on `/map`
with `robotN/map` frame IDs, while the merger was waiting on `/robotN/map`. RViz also
received no robot TF because it listens to global TF topics. The following changes
directly address that evidence:

- SLAM-only map remaps separate the two local grids and reserve `/map` for fusion.
- The TF aggregator makes both robot trees visible in RViz without removing Nav2's
  isolation.
- Merger startup diagnostics expose a missing input instead of failing silently.
- Nav2's behavior-tree loop is 10 Hz instead of 100 Hz, and its controller loop is
  10 Hz instead of 20 Hz.
- Cameras and inference are 5 Hz at 640x480 instead of 30 Hz at 1920x1080.
- Mission success or timeout now terminates the launch, and BT teardown avoids
  destroying the same ROS node twice.

The November 25 run verified map fusion and TF, and Robot 2 detected the victim at
181 simulated seconds. It exposed two later blockers: the stock collision sill made
the victim room unreachable, and both BTs repeatedly reported `no free victim
approach sample`. The current launch opens the existing doorway, places both initial
poses inside accessible rooms, permits an unknown-cell fallback approach, and
uses a wall-clock process exit after the mission result.

A later November 25 run exposed three additional interface errors. RViz rejected the
global `/tf` relay because it offered best-effort reliability, the response BT checked
the sector-masked map, and vision transformed delayed images with the latest robot
pose. It also showed response and frontier goals alternating after planning failures.
The current code uses reliable visualization TF, the full merged response map,
exact image-stamped TF with a bounded pre-inference fallback, and an explicit
explore/retry cooldown with single Nav2 ownership.

One November 26 run showed Robot 1 finish its left sector near `(-6.73, -1.53)` while
Robot 2 entered a long all-frontiers-suppressed wait, motivating an experimental
work-stealing restart. The later 15:29 run disproved that policy: both robots converged
on goals near `(1.12, -0.13)`, producing 182 combined planning failures and repeated
spin/backup recoveries. Work stealing is therefore disabled, overlap is reduced from
0.75 m to 0.20 m, and the suppression timeout remains reduced from 90 s to 30 s.

The lower rates trade unused update frequency for simulation speed. A Waffle moving
at at most 0.5 m/s travels 5 cm between 10 Hz controller updates, and the project BT
itself still ticks at 5 Hz, so these rates remain appropriate for indoor navigation.

The November 26 15:06 launch did not terminate from a code exception. Fast DDS
reported repeated `Failed init_port ... open_and_lock_file failed` errors; both robot
spawners found and called `/spawn_entity` but never received a response, and Nav2
lifecycle discovery stalled until Ctrl-C. The launch now selects the packaged
`fastdds_udp_only.xml` profile. Local UDP avoids stale `/dev/shm` locks while retaining
normal ROS 2 discovery and QoS behavior on the simulation computer.

## Oral-defense questions

**Why a BT instead of the old state machine?** Priority and preemption are explicit
and inspectable. Leaves are modular, asynchronous work returns `RUNNING`, and
invalidated navigation cancels cleanly.

**How is duplicate work reduced?** Explorers receive complementary masked maps with
an overlap. Nav2 still receives the full map.

**What calls the peer?** The finder republishes its local report on
`/mission/victim_report`. Reliable transient-local QoS delivers it to both BTs; the
peer's higher-priority victim branch preempts exploration.

**Why not drive to the victim coordinate?** That point can be occupied and causes a
collision. Free ring samples keep both robots inside the metric on opposite sides.

**Why trust map merging?** Gazebo spawn poses are known, so deterministic transforms
fit this task better than uncertain feature matching. Live SLAM data is still fused;
there is no prebuilt solution map.

**How are false success claims prevented?** A separate monitor computes both TF
distances. Nav2 success and arrival messages alone cannot finish the mission.

**Main limitations?** Vision assumes calibrated camera/flat floor; a fixed split can
be uneven; known-pose merging assumes correct spawns; and launch-time topic/TF checks
must be repeated on the grading machine after PyTrees is installed.

The original architecture and milestones remain in `FINAL_PROJECT_PLAN.md`.
