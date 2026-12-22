# HELIX

[![CI](https://github.com/yusufdxb/helix/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/yusufdxb/helix/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-green)](LICENSE)

**Who may stop a robot when the monitoring itself may be wrong?** A monitor that stops too easily halts a healthy robot. One that dies or freezes can let a stop go.

**What was built.** HELIX watches a ROS 2 robot, decides by fixed rules whether it should hold still, and publishes a zero-velocity command until the fault reports stop. Navigation ranks below it, the operator's joystick above it. It repairs nothing itself.

**What was found:**

- **The monitor is wrong often enough to matter.** On an idle Unitree GO2, the whole chain ran on the robot's Jetson for 7 minutes and decided to stop 9 times, although no fault had been induced. The settings have been made less sensitive since. They now miss 61 of 62 sustained 10-sigma shifts added to recorded data.
- **A stop is only as alive as the node that sends it.** If the recovery node is killed or frozen during a stop, navigation drives again after about 0.5 s (12 of 12 software runs). Freezing only the node that measures topic rates can also release a stop while the sensor is still dead.
- **Not proven:** that a stop reaches the motors. On the robot, nothing subscribed to the command.

Do not rely on HELIX to stop a robot.

## How it works

```mermaid
flowchart TB
    G["Robot topics and logs"] --> S["<b>Detect</b><br/>heartbeats, metrics, error logs"]
    S -->|fault| D["<b>Diagnose</b><br/>four fixed rules"]
    D -->|stop or resume| R["<b>Hold and recover</b><br/>zero velocity at 20 Hz"]
    O["<b>Operator</b>"] -->|switches on| R
    R -->|priority 100| M["twist_mux"]
    N["Navigation"] -->|priority 50| M
    O -->|joystick, priority 200| M
    M -.->|not verified on a robot| B["Robot driver and motors"]
```

- **Detect.** Three nodes watch heartbeats, numeric metrics and error logs. Adapters turn robot topics into metrics. What no adapter covers is invisible.
- **Diagnose.** A LiDAR-unit rate fault or a critical log message asks for a stop. A crashed node is only logged.
- **Hold.** The recovery node checks an allowlist and a cooldown, logs every decision, and sends zero velocity until the hold ends.
- **Recover.** After 3 s without a new fault, the hold is released automatically. HELIX does not restart or repair anything.
- **The operator** switches the recovery node on (it is off by default), can override a hold with the joystick, finds and fixes the cause, and keeps an independent way to stop the robot.

An optional local language model can describe faults in plain words. It has no path to the commands and is off by default. More in [ARCHITECTURE.md](ARCHITECTURE.md).

## Evidence on the robot

Unitree GO2, 2026. Most raw recordings are kept offline; the links lead to what is in the repository.

| Date | What ran | What was observed |
|---|---|---|
| 3 April | Detection on a PC beside the robot, 60 s | [4 fault reports](results/helix_overhead_with_adapter.json) from a changing LiDAR rate; cause unknown |
| 15 April | Detection on the Jetson, 30 min | [No node died](results/jetson_persistent_30min_v3.json) |
| 15 April | Fault injection, 12 min, robot lying with motors released | [1 of 3 faults detected](results/ground_truth_injection.json): an injected error log, within about 2 s. A covered LiDAR and an unplugged microphone were missed |
| 17 April | Detection and adapters on the Jetson, 1 h | [No node died](docs/GO2_HARDWARE_EVIDENCE.md); 151 fault reports with no fault induced |
| 23 April | The whole chain on the Jetson, 439 s, robot idle | [30 faults, 14 decisions, 3,064 zero commands](dashboard/assets/events.json); [no subscriber](docs/closed_loop_demo.md) |
| 6 October | Detection and adapters, 18 min, robot standing | [1 fault report](hardware_eval_20261006/README.md) with no fault induced |

Shorter and failed sessions are in the [full record](docs/GO2_HARDWARE_EVIDENCE.md). The April runs used a more sensitive detector threshold than the one shipped now.

## Evidence in software

No robot was involved in any of this.

- **Faults injected into the stop path**, using real processes, the real `twist_mux`, and stand-ins for navigation and the driver ([data](results/stop_chain_faults.json)):
  - Recovery node killed during a stop: navigation drove again after about 0.5 s, in 6 of 6 runs. Restarting the node did not help, because it does not remember the hold.
  - Recovery node frozen for 3 s: navigation drove until it woke up, in 6 of 6 runs.
  - `twist_mux` killed during a stop: its output went silent. What the GO2's driver does then is unknown.
- **Clock steps.** With CycloneDDS, the middleware on the robot, setting the clock back 30 s stalls an idle node. With ordinary timers a held stop then went silent for the remaining 30 s, in 3 of 3 runs. HELIX now publishes the stop from its own thread on a monotonic clock, and the longest gap at a receiver was 0.066 s. FastDDS did not stall. These runs lasted 31 s, too short to show a second effect of CycloneDDS: processes can lose each other for about 6 s, starting about 1 to 7 s plus the size of the step after it. This is possible from a step of 3 s, likely from 5 s, and not certain ([data](results/cyclonedds_step_repro_vm.json)). The stop is still published in that time but may not arrive, and HELIX does not prevent it. All clock steps were real, in a virtual machine, not on a robot ([data](results/clock_step_transport_vm.json)).
- **Detector.** On recorded GO2 data with 62 synthetic faults of each kind, the shipped settings catch every topic that goes silent but only 1 of 62 sustained 10-sigma shifts: the fault fills the window it is compared with. Other settings catch 60 of 62 and are not yet the default ([analysis](analysis/README.md)).

## What is open

- **Nothing outside the recovery node enforces a stop.** The heartbeat monitor reports its death, but no component acts on it. Independent stop enforcement is being built for version 3 and is not verified.
- **The last links are untested:** the GO2's driver and motion controller have never received a stop from this code in a recorded run on `main`. [Every link, with its status](docs/STOP_CHAIN.md). At least one public driver would drop it: [`go2_ros2_sdk`](https://github.com/abizovnuralem/go2_ros2_sdk/blob/b440609591a249e7bdd4bbc88e056a3660575447/go2_robot_sdk/go2_robot_sdk/application/services/robot_control_service.py#L22-L32) sends a move command only if a velocity is not zero, so HELIX's zero velocity would never reach the robot through it. This is from reading its source, not from a test.
- **False stops at startup.** HELIX can ask for a stop 2 to 4 s after it starts although the sensor is healthy, because it compares the first readings with a baseline of two or three values. In software on a busy CPU, with the sensor started first, this happened in 8 of 44 starts with FastDDS and in none of 12 with CycloneDDS ([data](results/startup_false_stop.json)). Proposed, not built: no verdict before a minimum number of real readings, while a sensor that never connects is still reported.
- **Late faults on slow topics.** With one sample per second, as on `/diagnostics`, a stall of the detector delays a fault to 5 to 7 s instead of 2 s. Proposed, not tested: raise the detector's restart limit from 1.0 to 1.5 s.
- **The all-clear is not checked.** After 3 s without a fault report, the hold ends. HELIX does not ask whether the monitors were running in that time ([limitations](docs/LIMITATIONS.md)).
- **`twist_mux` uses the wall clock.** After a step back, an idle joystick can block both the stop and navigation.
- **Few hardware runs.** One robot, runs of up to an hour, one successful injected detection.

## Reproduce

Without ROS:

```bash
git clone https://github.com/yusufdxb/helix.git && cd helix
pip install "pytest<8" pytest-timeout pyyaml
python3 -m pytest tests --ignore=tests/sim_integration
```

With ROS 2 Humble:

```bash
mkdir -p ~/helix_ws/src && cd ~/helix_ws/src
git clone https://github.com/yusufdxb/helix.git && cd ..
source /opt/ros/humble/setup.bash
colcon build --symlink-install && source install/setup.bash
ros2 launch helix_bringup helix_sensing.launch.py    # detection
ros2 run helix_bringup helix_fault_injector          # test faults, second terminal
```

The commands for the stop-path and clock-step results are at the end of [docs/STOP_CHAIN.md](docs/STOP_CHAIN.md).

## More

[Limitations](docs/LIMITATIONS.md) | [Validation by component](docs/VALIDATION.md) | [Results](docs/RESULTS.md) | [Development](docs/DEVELOPMENT.md) | [Comparison with other ROS 2 tools](docs/comparison.md) | [Testing](TESTING.md)
