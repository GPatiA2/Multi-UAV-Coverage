# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is an **Aerostack2** project using the multirotor simulator. It orchestrates one or more simulated drones via ROS2, providing several mission execution paradigms.

## Launching the Stack

All commands must be run from the project root.

```bash
# Single drone (drone0)
./launch_as2.bash

# Swarm (drone0, drone1, drone2)
./launch_as2.bash -m

# Ground station (RViz + monitoring)
./launch_ground_station.bash

# Stop everything
./stop.bash
# or force-kill all tmux sessions:
tmux kill-server
```

Key flags for `launch_as2.bash`:
- `-c pid` / `-c df` — motion controller: `pid_speed_controller` (default) or `differential_flatness_controller`
- `-m` — launch swarm (uses `config/world_swarm.yaml` instead of `config/world.yaml`)
- `-n drone0,drone1` — explicit namespace list
- `-g` — use gnome-terminal instead of tmux

## Running Missions

All mission scripts share `-v` (verbose) and `-s` (use sim time) flags.

```bash
python3 mission.py                    # single drone, direct Python API
python3 mission_swarm.py              # swarm choreography (requires -m stack)
python3 mission_interpreter.py        # JSON-plan interpreter
python3 mission_behavior_tree.py      # triggers the running behavior tree
python3 mission_auction.py            # auction-based point assignment (requires -m stack)
python3 mission_gps.py                # GPS-based single drone mission
```

## Architecture

### Per-drone node stack (tmuxinator/aerostack2.yaml)

Each drone namespace runs these ROS2 nodes:
1. **Platform** — `as2_platform_multirotor_simulator`: simulated flight dynamics, reads `config/uav_config.yaml` and the world config
2. **State Estimator** — `as2_state_estimator`
3. **Motion Controller** — `as2_motion_controller` with the chosen plugin
4. **Motion Behaviors** — `as2_behaviors_motion`, trajectory generation, point gimbal
5. **Behavior Tree executor** — `as2_behavior_tree`, loads a tree from `trees/`
6. **Alphanumeric viewer** — terminal monitor for the drone

### Mission paradigms

| File | Approach | Key classes |
|---|---|---|
| `mission.py` | Direct Python API (blocking calls) | `DroneInterface` |
| `mission_swarm.py` | Swarm with async behaviors | `SwarmConductor`, `Dancer(DroneInterface)` |
| `mission_interpreter.py` | JSON plan | `MissionInterpreter`, `Mission` |
| `mission_behavior_tree.py` | Trigger running BT via `start` topic | `StartBehaviorTree(Node)` |
| `mission_auction.py` | Auction-based task allocation | `AuctionDrone(DroneInterface)` |

### DroneInterface / module system

`DroneInterface` (from `as2_python_api`) extends `DroneInterfaceBase` and composes behavior modules:
- Built-in: `self.takeoff`, `self.go_to`, `self.follow_path`, `self.land`
- Optional modules are added in subclasses, e.g. `self.auction = AuctionModule(drone=self)`

Each module is a callable that internally sends an **ROS2 action goal** to the matching behavior server running on the drone. Blocking by default; pass `wait=False` for async. After a blocking call, access `module.result` for the action result.

Drone identity: `drone.drone_id` returns the ROS namespace string (e.g. `'drone0'`).

### Auction module

`AuctionModule` (alias `auction`) wraps an `Auction` action:
- **Goal**: `name` (str), `elements` (list of `AuctionItem`), `type` (str, e.g. `'greedy'`), `bidders` (list of drone namespaces)
- **Result**: `winners` (list of drone namespaces), `elements` (list of `AuctionItem`) — `winners[i]` is assigned to `elements[i]`
- `AuctionItem` fields: `name` (str), `feature_names` (list[str]), `features` (list[float64])

One drone acts as **auctioneer** (calls `run_auction()`); all participating drones, including the auctioneer, are listed as `bidders`.

### Configuration files

| File | Purpose |
|---|---|
| `config/world.yaml` | Single-drone world: GPS origin + drone0 initial pose |
| `config/world_swarm.yaml` | Swarm world: drone0 at x=−2, drone1 at x=2, drone2 at origin |
| `config/config.yaml` | Shared node parameters for all per-drone nodes |
| `config/uav_config.yaml` | UAV physical parameters for the simulator |
| `config/pid_speed_controller.yaml` | PID controller tuning |
| `config/differential_flatness_controller.yaml` | DF controller tuning |

To add drones to a world, add entries under the respective `world_*.yaml` file following the existing pattern.

### Behavior Trees

XML trees in `trees/` are loaded by the `as2_behavior_tree` node (configured in `tmuxinator/aerostack2.yaml`). The tree waits for a message on the `start` topic before executing — `mission_behavior_tree.py` publishes that trigger.
