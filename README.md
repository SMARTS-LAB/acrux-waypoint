# acrux-waypoint: Acrux waypoint mission

[![CI](https://github.com/SMARTS-LAB/acrux-waypoint/actions/workflows/ci.yml/badge.svg)](https://github.com/SMARTS-LAB/acrux-waypoint/actions/workflows/ci.yml)
![ROS 2](https://img.shields.io/badge/ROS%202-Humble-blue)
![License](https://img.shields.io/badge/license-MIT%20(our%20code)-green)

A waypoint mission for the **Acrux** mobile robot (RigBetel Labs / VEEROBOT: LiDAR, Intel RealSense D435i,
ESP32 motor controller, Nav2), built in the SMARTS Lab ROS 2 course. Acrux carries a payload to up to
**4 pre-surveyed waypoints** in turn. At each one it **stops and waits until the operator says "yes"**, then drives
**home**. It avoids obstacles on the way, with a collision monitor **on the robot** as the last safety layer.

| Gazebo: heading to waypoint 3 | Gazebo: home, mission done |
|---|---|
| ![wp3](media/06-rviz-heading-wp3.png) | ![done](media/08-rviz-home-done.png) |

Gazebo run (2026-11-09): all 4 waypoints served and back home ([`media/mission-run.log`](media/mission-run.log),
video [`media/acrux-mission-rviz.webm`](media/acrux-mission-rviz.webm)).

**Status:** the state machine and tools are unit-tested (87 tests, CI on every push), and the mission ran
end to end in Gazebo. Remote tooling, sensors and a first motion test work on the real robot. **The mission has
not yet run on the real robot**: no surveyed spots yet, and the localization / `cmd_vel` open items are listed
in [`docs/KNOWN_ISSUES.md`](docs/KNOWN_ISSUES.md).

## Start here

| I want to… | Read |
|---|---|
| set it up from a blank Ubuntu laptop | [`docs/SETUP.md`](docs/SETUP.md) |
| check my laptop and the robot are set up right | `scripts/doctor.sh` (or `scripts/doctor.sh sim`) |
| understand the plan, safety and event-day runbook | [`GUIDE.md`](GUIDE.md) |
| operate the robot remotely (SSH, VNC, GUI, dev mode) | [`tools/README.md`](tools/README.md) |
| fix something that broke | [`docs/TROUBLESHOOTING.md`](docs/TROUBLESHOOTING.md) |
| see how the project was built, step by step | [`docs/PROCESS.md`](docs/PROCESS.md) + `git log --reverse --stat` |
| know what works and what doesn't yet | [`docs/KNOWN_ISSUES.md`](docs/KNOWN_ISSUES.md) |
| read the lab record / manual | [`LAB-RECORD.md`](LAB-RECORD.md), [`docs/LAB-MANUAL.md`](docs/LAB-MANUAL.md) |
| read the robot supplier's code | [`vendor/acrux/`](vendor/acrux/) ([`SOURCE.md`](vendor/acrux/SOURCE.md)) |
| report a problem | [Issues](https://github.com/SMARTS-LAB/acrux-waypoint/issues): templates ask for the doctor output |

## How it fits together

```
 LAPTOP  Ubuntu 22.04 + ROS 2 Humble              ACRUX  Ubuntu 22.04 + ROS 2 Humble (supplier stack)
 ┌──────────────────────────────────┐   Wi-Fi    ┌───────────────────────────────────────────────┐
 │ mission_node.py                  │    DDS     │ Nav2: planner, controller, costmaps           │
 │   mission.py  (state machine)    │ ─────────► │ AMCL / Cartographer   LiDAR /scan             │
 │   waypoints.yaml  (home + 4)     │ NavigateTo │ RealSense /camera/points                      │
 │   you type y s r p h q           │    Pose    │ collision monitor  ◄── last-line safety (ours) │
 │ tools/acrux_gui.py  (E-STOP,     │            │   cmd_vel → [stop / slow] → ESP32 → wheels     │
 │   map, camera, robot jobs)       │  SSH       │                                               │
 └──────────────────────────────────┘ ─────────► └───────────────────────────────────────────────┘
```

The mission states: `IDLE → NAVIGATING → AT_WAYPOINT (wait for "y") → … → RETURNING_HOME → DONE`. Nav2 failures
get an automatic retry, then `BLOCKED` until the operator says retry, skip or home. Details: [`GUIDE.md`](GUIDE.md) §5.

## Run the mission

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0                                    # same as the robot (tools/acrux.env)
python3 mission_node.py --count 3 --waypoints waypoints_surveyed.yaml
```

| Flag | Meaning |
|------|---------|
| `--count N` | **Required.** Number of waypoints (1–4). No default on purpose |
| `--waypoints PATH` | Waypoints file (default `waypoints.yaml`) |
| `--sim` | Gazebo run (`use_sim_time`) |
| `--set-initial-pose` | Publish `home` as the AMCL initial pose (robot must really be at home) |
| `--no-wait` | Don't wait for Nav2/AMCL lifecycle nodes |
| `--allow-unsurveyed` | Drive even though `surveyed: false` (simulation only) |

Live commands (type in the terminal, or publish `std_msgs/String` to `/waypoint/command`):
`y`/Enter next · `s` skip · `r` retry · `p` pause/resume · `h` home · `q` quit · `?` status.
Do **not** start it with `ros2 launch`, because launch does not forward the keyboard.

Safety layer, **on the robot** (after `tools/acrux deploy`; find the real topic names first, GUIDE §7):

```bash
ros2 launch ~/waypoint_mission/launch/safety.launch.py cmd_vel_in:=<nav2 output> cmd_vel_out:=cmd_vel
```

Lab tools, in the order you need them:

```bash
python3 lab_preflight.py                  # 1. what is actually running? (read-only)
ros2 launch ~/waypoint_mission/launch/localization.launch.py map:=$HOME/maps/lab.yaml   # 2. on the robot
python3 survey_spots.py --spots 4         # 3. drive to each spot, press Enter -> waypoints_surveyed.yaml
python3 mission_node.py --count 3 --waypoints waypoints_surveyed.yaml
```

`localization.launch.py` must not run alongside Cartographer or the supplier's `navigation.launch.py
exploration:=False`. See the header of that file and GUIDE §8.

## Layout

| Path | Role |
|------|------|
| `mission.py` | Pure-Python state machine: commands + Nav2 results in, actions out. No ROS |
| `waypoint_config.py` | Loads and validates `waypoints.yaml` (max 4, `surveyed` flag) |
| `mission_node.py` | ROS 2 adapter (laptop): Nav2 goals via `nav2_simple_commander`, live commands |
| `waypoints.yaml`, `waypoints_sim.yaml` | Home + 4 spots: real (placeholders until surveyed) and for Gazebo room2 |
| `config/collision_monitor.yaml`, `launch/safety.launch.py` | Stop/slow boxes for Nav2's collision monitor (robot side) |
| `launch/localization.launch.py` | AMCL + map_server on a saved map (robot side; **not yet run**) |
| `survey_spots.py` | Records home + waypoint spots from the live `/amcl_pose` |
| `lab_preflight.py` | Read-only check of the GUIDE §14 open items |
| `tools/` | SSH CLI, GUI control panel, VNC, dev-mode switch, teleop, sensor tests, dev-mode SLAM/Nav2 ([README](tools/README.md)) |
| `scripts/` | `install.sh` (laptop installer), `doctor.sh` (environment checker) |
| `tests/` | pytest: state machine, config, survey maths/writer, preflight parsers (87 tests) |
| `vendor/acrux/` | The robot supplier's code, copied unchanged at a pinned commit (no license declared, see `SOURCE.md`) |
| `media/` | Gazebo screenshots, video, mission log, capture notes |
| `docs/` | Setup, troubleshooting, known issues, process, lab manual |
| `GUIDE.md`, `LAB-RECORD.md` | Plan/design/runbook and the lab record |

## Tests

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest -q    # 87 tests, no ROS needed
```

On Windows (tests only): `py -m venv .venv`, `.venv\Scripts\activate`, `pip install -r requirements.txt`, `pytest`.

## License

Our code (everything outside `vendor/`) is MIT, see [`LICENSE`](LICENSE). `vendor/acrux/` is RigBetel Labs'
code, copied as supplied to the lab. It declares no license, so none is granted here; see
[`vendor/acrux/SOURCE.md`](vendor/acrux/SOURCE.md).
