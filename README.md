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
| set it up from a blank Ubuntu laptop | [Step by step](#step-by-step-from-clone-to-a-running-mission) below, details in [`docs/SETUP.md`](docs/SETUP.md) |
| check my laptop and the robot are set up right | `scripts/doctor.sh` (or `scripts/doctor.sh sim`) |
| understand the plan, safety and event-day runbook | [`GUIDE.md`](GUIDE.md) |
| operate the robot remotely (SSH, VNC, GUI, dev mode) | [`tools/README.md`](tools/README.md) |
| fix something that broke | [`docs/TROUBLESHOOTING.md`](docs/TROUBLESHOOTING.md) |
| see how the project was built, step by step | [`docs/PROCESS.md`](docs/PROCESS.md) + `git log --reverse --stat` |
| know what works and what doesn't yet | [`docs/KNOWN_ISSUES.md`](docs/KNOWN_ISSUES.md) |
| read the lab record / manual | [`LAB-RECORD.md`](LAB-RECORD.md), [`docs/LAB-MANUAL.md`](docs/LAB-MANUAL.md) |
| read the robot supplier's code | [`vendor/acrux/`](vendor/acrux/) ([`SOURCE.md`](vendor/acrux/SOURCE.md)) |
| report a problem | [Issues](https://github.com/SMARTS-LAB/acrux-waypoint/issues): templates ask for the doctor output |

## Step by step: from clone to a running mission

Every step says **where** it runs and ends with a **check**. If a check fails, fix it before the next step
(`scripts/doctor.sh` prints the fix). Full detail: [`docs/SETUP.md`](docs/SETUP.md).

**You need:** a laptop with **Ubuntu 22.04** (native install), internet, and `sudo`. For the real robot, also the
Acrux (Ubuntu 22.04 + ROS 2 Humble, supplier image) on the same Wi-Fi, and a person at its power switch.

### Files you edit

| File | What to put in it | When |
|---|---|---|
| `tools/acrux.env` | `ACRUX_HOST` (robot IP, ours `192.168.0.110`), `ACRUX_USER` (`bot`), `ACRUX_KEY`, `ACRUX_ROS_DOMAIN_ID` (0 unless the lab gives you one). No passwords go here | step 4 |
| `~/.bashrc` (laptop) | the `source` / `export` lines from step 3 | step 3 |
| waypoints file | **don't type poses by hand**: the GUI writes `tools/waypoints_gui.yaml`, or `survey_spots.py` writes `waypoints_surveyed.yaml` (step 7) | step 7 |
| `~/acrux_sim_ws/src/...` (simulation only) | 3 small fixes to the copied supplier packages (step 6) | step 6 |

Nothing in `vendor/` is ever edited.

### 1. Clone (laptop)

```bash
sudo apt update && sudo apt install -y git
git clone https://github.com/SMARTS-LAB/acrux-waypoint.git
cd acrux-waypoint                    # every laptop command below runs from here
```

Check: `ls` shows `mission_node.py`, `tools/`, `scripts/`, `vendor/acrux/`. (Clone on Ubuntu, not Windows.)

### 2. Install (laptop)

```bash
scripts/install.sh                   # add --sim for the Gazebo simulation
```

It refuses anything but Ubuntu 22.04, then installs ROS 2 Humble + `nav2_simple_commander` + Python libraries +
SSH/rsync/VNC tools (with `--sim`: Gazebo, Nav2, Cartographer, and a build of the supplier sim packages in
`~/acrux_sim_ws`), creates `.venv` for the tests and runs the doctor. It asks before each install; safe to re-run.

### 3. Shell setup (laptop)

Add to the end of `~/.bashrc`, then **close the terminal and open a new one**:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0               # same as ACRUX_ROS_DOMAIN_ID in tools/acrux.env
```

Check: `scripts/doctor.sh --no-network --tests` shows no FAIL in sections 1–6 (87 tests pass; a WARN about
placeholder waypoints is expected).

**No robot? Skip to step 6.**

### 4. Connect to the robot (laptop)

1. Join the robot's Wi-Fi (network name and password come from the lab, not this repo).
2. Check `tools/acrux.env` (IP, user) and change it if your robot differs.
3. Make an SSH key and install it on the robot. This is the only time you type the robot password:

```bash
tools/setup-key.sh
tools/acrux status                   # hostname, uptime, workspace, running nodes
```

Check: `scripts/doctor.sh` gives PASS for ping, SSH key login, and Ubuntu 22.04 + Humble on the robot.

### 5. Prepare the robot (once)

```bash
tools/acrux push tools/fastdds_udp.xml fastdds_udp.xml     # UDP-only DDS profile (skip if the doctor says it is there)
tools/acrux deploy                                         # mission files -> robot ~/waypoint_mission/
tools/acrux ros 'ros2 pkg list | grep collision_monitor'   # empty output = not installed
```

If the collision monitor is missing: `tools/acrux shell`, then on the robot
`sudo apt install -y ros-humble-nav2-collision-monitor` and `exit`.

Check: in the robot section of `scripts/doctor.sh`, the collision monitor, `fastdds_udp.xml` and ESP32 lines all PASS.
Then `python3 lab_preflight.py` (read-only) shows what the robot is actually running; record it in
[`GUIDE.md`](GUIDE.md) §14.

### 6. Run in simulation (laptop, no robot)

Needs `scripts/install.sh --sim`. First apply the 3 sim-only fixes **in `~/acrux_sim_ws/src/`** (never in `vendor/`):

| File | Change |
|---|---|
| `acrux_description/urdf/acrux.gazebo` | `<publish_odom>` and `<publish_odom_tf>` → `true` |
| `acrux_navigation/config/nav2_params.yaml` | AMCL `base_frame_id: "base_footprint"` → `"base_link"` |
| `acrux_navigation/config/nav2_params.yaml` | AMCL `robot_model_type: "differential"` → `"nav2_amcl::DifferentialMotionModel"` |

```bash
(cd ~/acrux_sim_ws && colcon build --symlink-install)
```

Then open 4 terminals in the repo folder. Start each one with these lines:

```bash
source ~/acrux_sim_ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1          # the sim must never reach a real robot on the same Wi-Fi
NAV=$(ros2 pkg prefix acrux_navigation)/share/acrux_navigation
```

```bash
ros2 launch acrux_gazebo spawn_robot.launch.py                                          # terminal 1: Gazebo + robot
ros2 launch launch/localization.launch.py map:=$NAV/maps/room2.yaml use_sim_time:=True  # terminal 2: map + AMCL
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=True params_file:=$NAV/config/nav2_params.yaml   # terminal 3: Nav2
python3 mission_node.py --sim --count 4 --waypoints waypoints_sim.yaml --allow-unsurveyed --set-initial-pose   # terminal 4
```

In terminal 4 press **y** (or Enter) at each waypoint. Check: it ends with `Home. Mission complete.` like
[`media/mission-run.log`](media/mission-run.log). These sim steps were rebuilt from notes and have not been re-run
since 2026-11-09. If Nav2's behavior server fails, use `params_file:=tools/nav2_dev_params.yaml` and report it in an issue.

### 7. Run on the real robot (GUI)

Clear the floor and have a person at the power switch. Then, on the laptop:

```bash
tools/acrux_gui.py
```

1. **Development mode:** click **Switch to DEVELOPMENT** (the robot reboots and the GUI reconnects).
   Then, in the *Drivers* box, **Start** *Motor bridge* and *LiDAR*.
2. **Make the map:** stand the robot on its home spot, facing the way "home" should face. Click **Start SLAM**,
   then **Start Nav**. Drive slowly round the whole area with **W/A/S/D** (hold; capped at 0.2 m/s).
3. **Place the spots:** in *Home & waypoint spots*, **HOME → Here** (the robot is at home), then for each
   **Waypoint 1–4 → Place** (click-drag on the map toward where the robot should face). This writes
   `tools/waypoints_gui.yaml` (`surveyed: true`) and selects it in the mission panel.
4. **Safety layer on the robot:** first find the real `cmd_vel` chain (`tools/acrux ros 'ros2 topic info /cmd_vel -v'`,
   GUIDE §7), then start the collision monitor from **Robot jobs (ROS stacks)...** (not yet run on the robot, see
   [`docs/KNOWN_ISSUES.md`](docs/KNOWN_ISSUES.md)).
5. **Run:** set the waypoint count (1–4) and click **Start mission program**. At each waypoint press **Next (y)**.
   **Skip / Retry / Pause/Resume / Home** do what they say. **E-STOP (Space)** stops everything; **RELEASE E-STOP** continues.

Spots stay valid only for the SLAM session they were placed in. Without the GUI, the same steps are
`python3 survey_spots.py --spots 4` and `python3 mission_node.py --count 3 --waypoints waypoints_surveyed.yaml`
(GUIDE §10–§11).

**Finish:** stop the mission program, then click **Switch to DEMO** to put the robot back on its autostart stack
(or run `tools/dev-mode.sh off`).

### 8. Something wrong?

`scripts/doctor.sh` (or `scripts/doctor.sh sim`) → [`docs/TROUBLESHOOTING.md`](docs/TROUBLESHOOTING.md) →
[`tools/README.md`](tools/README.md) §7 → open an [issue](https://github.com/SMARTS-LAB/acrux-waypoint/issues) with
`scripts/doctor.sh --report doctor-report.txt`.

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

## Mission command reference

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
