# HELIX

Fault detection for ROS 2 robots. It watches topics, heartbeats and logs, decides by fixed rules and publishes a stop command.

<a href="docs/STOP_CHAIN.md#clock-steps"><picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/clock-step-dark.svg"><img src="docs/figures/clock-step-light.svg" alt="Longest gap in the stop command when the computer's clock is set back by 30 s. Ordinary ROS timers: 30 s in all three runs. HELIX: 0.07 s."></picture></a>
<sub>Longest gap in a held stop command when the computer's clock is set back by 30 s, three runs each. CycloneDDS, real clock steps in a virtual machine.</sub>

| On a Unitree GO2's computer, 439 s, robot idle | |
|---|---|
| Fault reports | 30 |
| Decisions to stop or resume | 14 |
| Zero-velocity commands published | 3,064 |

No fault was induced and nothing on the robot listened to the command, so this shows the software chain, not a stopped robot ([all runs on the robot](docs/RESULTS.md#evidence-on-the-robot)).

## What I built

- **Detection:** three nodes for heartbeats, numeric metrics and error logs, with adapters that turn the GO2's topics into metrics.
- **Decision:** four fixed rules as pure functions, so every decision can be replayed. An allowlist and a cooldown limit what they can ask for, and every action is logged.
- **A stop that survives a clock step.** With CycloneDDS, setting the clock back stalls ordinary timers. The stop now has its own thread on a monotonic clock. One effect is open: after a step, CycloneDDS processes can lose each other for about 6 s ([details](docs/LIMITATIONS.md#wall-clock-steps-and-cyclonedds)).
- **Fault injection into the stop path:** real processes killed, frozen and restarted during a stop, on two middlewares, with a table of what the robot's driver would receive.
- **A detector study** on recorded GO2 data that sweeps 570 settings and explains why the current ones miss sustained shifts.

## How it works

<picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/flow-dark.svg"><img src="docs/figures/flow-light.svg" alt="Topics and logs are watched, four rules decide, and the hold node sends zero velocity to twist_mux above navigation and below the joystick."></picture>

The hold outranks navigation, and the operator's joystick outranks the hold. It is off until the operator switches it on.

## Run it

Without ROS:

```bash
git clone https://github.com/yusufdxb/helix.git && cd helix
pip install "pytest<8" pytest-timeout pyyaml
python3 -m pytest tests --ignore=tests/sim_integration
```

[Build and launch with ROS 2 Humble](docs/DEVELOPMENT.md#reproduce-in-brief).

**On a robot:** do not rely on HELIX to stop it. Keep an independent stop within reach ([what is tested and what is not](docs/STOP_CHAIN.md)).

## Evidence

[Results](docs/RESULTS.md) · [The stop path, link by link](docs/STOP_CHAIN.md) · [Limitations](docs/LIMITATIONS.md) · [Detector study](analysis/README.md) · [Comparison with other ROS 2 tools](docs/comparison.md) · [Architecture](ARCHITECTURE.md)

MIT license.
