# Station Gripper

ROS 2 packages for a fixed 6-DOF arm with a vacuum gripper. The arm picks items from an inbound tote on a
conveyor and places them in an outbound tote. A wrist camera finds the items, MoveIt 2 plans the motion, and
light curtains and an E-stop can halt it.

**ROS 2 Jazzy · Ubuntu 24.04 · Gazebo Harmonic · MoveIt 2 · ros2_control · YOLOv8**

> **Status:** the full station runs in simulation. It cannot drive a real arm yet: the CAN protocol and the
> drivers for the real vacuum, camera, conveyor and light curtains are not written. See
> [Limitations](#limitations).

## How it works

```mermaid
flowchart LR
    client[HTTP client] --> api[mission_api]
    api -->|StationPick action| picker[station_picker]
    picker -->|DetectItem| detector[item_detector]
    picker -->|plan, execute| moveit[MoveIt 2]
    picker -->|SetVacuum| vacuum[vacuum gripper]
    picker --> conveyor[conveyor]
    moveit --> controller[arm_controller]
    curtains[light curtains, E-stop] --> safety[safety_monitor]
    safety -->|speed scaling, stop| controller
    controller --> arm[Gazebo, mock bus or CAN bus]
```

For each item, the station:

1. waits for a tote at the conveyor's end stop;
2. detects the item with YOLOv8, then fits a plane to the depth image to find the flat patch for the suction cups;
3. moves in, switches on the vacuum and checks the grip, with a second attempt if it fails;
4. places the item in a free cell of the outbound tote.

Motions use the Pilz planner first and fall back to OMPL RRTConnect. Inverse kinematics is closed-form.

## Packages

| Package | Contents |
|---|---|
| `arm_station_description` | URDF and meshes, generated from CAD |
| `robot_interfaces` | `StationPick` action, `DetectItem` and `SetVacuum` services, `VacuumState` message |
| `robot_arm_hardware` | ros2_control driver with limits, gravity feed-forward and brakes; mock bus and CAN template |
| `robot_simulation` | Gazebo world, station layout, controllers, simulated vacuum, totes and light curtains |
| `robot_manipulation` | MoveIt config, inverse kinematics, item detector, pick pipeline, hand-eye calibration |
| `robot_tasks` | Station job, safety monitor, HTTP API, bringup, measurements |
| `easy_handeye2` | Unchanged third-party calibration package, see [ORIGIN.md](easy_handeye2/ORIGIN.md) |

## Install

You need Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html). This repository is the
`src` folder of a colcon workspace:

```bash
mkdir station_arm_ws && cd station_arm_ws
git clone https://github.com/pan-k15/station_gripper.git src

source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
python3 -m pip install --user --break-system-packages open3d ultralytics "numpy<2"

colcon build --symlink-install
source install/setup.bash
```

`open3d` and `ultralytics` come from pip because rosdep does not have them for Ubuntu 24.04. ROS Jazzy needs
numpy 1.x.

Run all commands below from the workspace root (`station_arm_ws`), with `install/setup.bash` sourced.

## Quick start

Start the whole station in simulation:

```bash
ros2 launch robot_tasks bringup.launch.py api:=true gui:=true
```

Once `station_picker` logs `ready`, use a second terminal to bring in a full tote and pick two items:

```bash
ros2 service call /inbound/request_tote std_srvs/srv/Trigger
ros2 action send_goal -f /station_pick robot_interfaces/action/StationPick "{item_class: box_small, count: 2}"
```

The item classes are `box_small`, `box_medium`, `bottle_pack` and `pouch`.

### Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `hardware` | `sim` | `sim`: Gazebo. `mock`: driver code on an in-memory bus; the arm moves but jobs are refused. `real`: CAN bus, not finished |
| `rviz` | `true` | RViz with the planning scene and camera image |
| `gui` | `false` | Gazebo window, `sim` only |
| `tasks` | `true` | Station job and safety monitor. **With `false`, nothing watches the light curtains or E-stop** |
| `api` | `false` | HTTP API on port 8000 |
| `can_interface` | from `actuators.yaml` | `real` only |

### Other commands

```bash
ros2 service call /station/release_tote std_srvs/srv/Trigger       # send the inbound tote away
ros2 service call /station/outbound_emptied std_srvs/srv/Trigger   # after the outbound tote is full (8 items)
ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"      # press the E-stop
ros2 topic pub --once /estop std_msgs/msg/Bool "{data: false}"     # release the button
ros2 service call /safety/reset std_srvs/srv/Trigger               # ready again after an E-stop
ros2 launch arm_station_description display.launch.py              # only the arm model, with joint sliders
```

## HTTP API

```bash
curl -X POST localhost:8000/station/picks \
  -H 'Content-Type: application/json' -d '{"item_class": "box_small", "count": 2}'
# 202 {"job_id": 1}

curl localhost:8000/station/status
# {"state": "PICKING", "job": {"id": 1, "item_class": "box_small", "count": 2, "picked": 1, "status": "running", "message": ""}}
```

A job ends as `done` or `failed`, with the reason in `message`.

| Error | Meaning |
|---|---|
| 409 | A job is already running, or the station refused this one (unknown class, not ready, E-stop) |
| 422 | Invalid request |
| 503 | The station is not running |
| 504 | The station did not answer |

The API has no login and listens on `127.0.0.1` only. If you change `host` in `tasks.yaml`, open it to a closed
network only.

## Configuration

| File | Sets |
|---|---|
| [`station.yaml`](robot_simulation/config/station.yaml) | Station layout, shared by the world, robot model, planning scene and tasks |
| [`items.yaml`](robot_simulation/config/items.yaml) | Item sizes and masses |
| [`pick.yaml`](robot_manipulation/config/pick.yaml) | Pick distances, speeds and attempts |
| [`item_detector.yaml`](robot_manipulation/config/item_detector.yaml) | Detector weights, confidence, hand-eye file |
| [`tasks.yaml`](robot_tasks/config/tasks.yaml) | Job timeouts, safety timing, API address |
| [`actuators.yaml`](robot_arm_hardware/config/actuators.yaml) | CAN IDs, gear ratios, zero offsets, joint limits |

## Safety behaviour

- **Light curtain broken, or silent for 0.5 s:** the arm stops. After 1 s clear, it ramps back to full speed
  within 1 s and finishes its motion.
- **E-stop:** the arm stops and the job ends. In `mock` and `real` the brakes engage and the drives switch off; in
  `sim` Gazebo pauses. To continue, release the button and call `/safety/reset`. The old motion does not resume.
- **Safety monitor stops:** the whole bringup shuts down.

> **This is software, not a safety function.** On a real station, the E-stop and light curtains must cut the
> drives through safety-rated hardware.

## Retrain the detector

Trained weights are included in `robot_manipulation/models/items.pt`. To make new ones from rendered images:

```bash
ros2 launch robot_simulation station.launch.py                                      # terminal 1
ros2 launch robot_manipulation manipulation.launch.py detector:=false               # terminal 2
ros2 run robot_manipulation generate_dataset.py --out datasets/items --images 400   # terminal 3
# stop terminals 1 and 2, then
ros2 run robot_manipulation train_detector.py --data datasets/items --out src/robot_manipulation/models/items.pt
colcon build --symlink-install --packages-select robot_manipulation
```

## Hand-eye calibration

This finds the pose of the wrist camera on `link5` with a ChArUco board. To try it in simulation:

```bash
ros2 launch robot_tasks bringup.launch.py tasks:=false                  # terminal 1
ros2 launch robot_manipulation hand_eye.launch.py                       # terminal 2
ros2 run robot_manipulation calibrate_hand_eye.py --sim-board \
  --board 0.45 0.0 0.65 --out src/robot_manipulation/config/hand_eye.yaml   # terminal 3
```

To use the result, set `hand_eye: config/hand_eye.yaml` in `item_detector.yaml` and rebuild. For a printed board,
create the image with `ros2 run robot_manipulation charuco_tracker.py --draw board.png`, print it at 100 %, and
enter the measured square sizes in [`charuco.yaml`](robot_manipulation/config/charuco.yaml).

## Tests and results

```bash
colcon test --packages-select robot_interfaces robot_arm_hardware robot_simulation robot_manipulation robot_tasks
colcon test-result --verbose

# with bringup running in sim
ros2 run robot_tasks check_station reach repeat safety
ros2 run robot_tasks check_station picks --picks 20 --totes 3
```

Measured in simulation on 26 December 2026, on a laptop with a GTX 1650:

| Check | Result |
|---|---|
| 20 picks from 3 totes | 20 of 20 placed |
| Cycle time per pick, one job per pick | mean 21.9 s (18.4 to 26.6 s) |
| Random tote points with a collision-free path | inbound 85.5 %, outbound 88.5 % |
| Light curtain message to standstill | 0.05 s |
| Item detector, 80 rendered validation images | mAP50 0.995, mAP50-95 0.942 |
| Hand-eye calibration, 15 samples | 0.68 mm and 0.04° from the true pose |

The simulated drives are ideal, and the detector was validated on images from the same simulation it was trained
on. Expect different numbers on real hardware.

## Limitations

**Before a real arm can run**

- The actuators and their protocol are not chosen, so the CAN bus is a template and `hardware:=real` refuses to
  start. Several values in `actuators.yaml` are assumptions, as marked in the file.
- The vacuum, pressure sensor, camera, conveyor and light curtains need drivers with the same topics and services
  as the simulation.
- The simulation uses a 0.75 m pedestal; the CAD has 0.60 m, from which the arm cannot reach all of both totes.
- The simulated arm stops at once. A real one needs a stopping ramp, and curtain distances based on it.

**In simulation**

- Items must lie flat in one layer. Partly hidden items are refused.
- The four cups need about 110 mm of flat surface to seal.
- Each job handles one item class. The inbound tote leaves after every job unless `release_tote` is `false`.

**Known issues**

- `move_group` often crashes with exit code -11 at shutdown. This is harmless.
- `test_collision_covers_visual` in `arm_station_description` fails: the link 2 mesh extends up to 20 mm beyond its
  collision shape. The station model adds a guard box to cover the gap.

## License

The packages are marked `Proprietary` in their `package.xml`, except `easy_handeye2`, which is
[LGPLv3](easy_handeye2/LICENSE.md).
