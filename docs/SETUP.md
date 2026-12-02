# Setup from scratch

This takes you from a blank laptop to Acrux driving the waypoint mission (or to the same mission in a
Gazebo simulation). Every step ends with a **check**. If a check fails, stop and read
[`TROUBLESHOOTING.md`](TROUBLESHOOTING.md) before going on.

`scripts/doctor.sh` checks all of this for you and says what to fix. Run it whenever something looks wrong.

## What you need

| | Laptop (you sit here) | Robot (Acrux) |
|---|---|---|
| OS | **Ubuntu 22.04**, native install (WSL2 only with mirrored networking, see below) | Ubuntu 22.04 (supplier image) |
| ROS 2 | **Humble**, the **same distro as the robot** | Humble (pre-installed, supplier stack under the `rigbetel-labs` user) |
| Runs | `mission_node.py` (the mission), `tools/acrux_gui.py` (control panel), RViz | Nav2, SLAM/AMCL, LiDAR, RealSense, ESP32 motor bridge, our collision monitor |
| Network | Same Wi-Fi as the robot | Fixed IP (ours: `192.168.0.110`), login user `bot` |

The mission runs on the laptop. The **safety layer runs on the robot**, so a dropped Wi-Fi link
cannot leave it driving blind (see [`GUIDE.md`](../GUIDE.md) §3 and §7).

**No robot?** Do steps 1–3 and then step 6 (simulation).

---

## 1. Get the code (laptop)

```bash
sudo apt update && sudo apt install -y git
git clone https://github.com/SMARTS-LAB/acrux-waypoint.git
cd acrux-waypoint
```

**Check:** `ls` shows `mission_node.py`, `tools/`, `scripts/`, `vendor/acrux/`.

> Clone on Ubuntu, not on Windows. Windows line endings break the shell tools; the doctor flags it.

## 2. Install everything (laptop)

```bash
scripts/install.sh            # add --sim for the Gazebo simulation
```

What it does (it asks before each install and skips anything already there):

1. Refuses to continue unless this is Ubuntu 22.04.
2. Adds the official ROS 2 apt source (the `ros2-apt-source` package from the
   [ROS 2 Humble install guide](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)).
3. Installs `ros-humble-desktop`, `ros-humble-nav2-simple-commander`, `ros-humble-nav2-msgs`, colcon,
   rosdep, the system Python libraries (`python3-yaml python3-numpy python3-tk python3-pil python3-pil.imagetk`)
   and `openssh-client rsync tigervnc-viewer`.
4. With `--sim`: Gazebo, Nav2, Cartographer, xacro, and a sim workspace in `~/acrux_sim_ws` (step 6).
5. Creates `.venv` with `requirements.txt` (for the tests), prints the `~/.bashrc` lines, runs the doctor.

## 3. Shell setup (laptop)

Add to the end of `~/.bashrc`, then **open a new terminal**:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0      # must match the robot, in EVERY terminal
```

> **ROS_DOMAIN_ID:** the supplier's start script sets none, so Acrux uses the default, **0**. If the lab gives
> your robot another number, put it in `tools/acrux.env` (`ACRUX_ROS_DOMAIN_ID`) and export the same here.
> Two robots on one domain see each other's topics.

**Check:**

```bash
scripts/doctor.sh --no-network --tests
```

Sections 1–6 PASS (a WARN about placeholder waypoints is expected until step 7); section 7 fails until step 4.

## 4. Connect to the robot (laptop → Acrux)

1. Join the robot's Wi-Fi (the lab gives you the network and password; they are not in this repo).
2. Check `tools/acrux.env`: `ACRUX_HOST=192.168.0.110`, `ACRUX_USER=bot`. Change them if your robot differs.
3. Create an SSH key and install it on the robot. This is the only time you type the robot password:

   ```bash
   tools/setup-key.sh
   tools/acrux status          # hostname, uptime, workspace, running nodes
   ```

**Check:** `scripts/doctor.sh` gives PASS for ping, SSH key login, Ubuntu 22.04 and Humble on the robot. The robot
section also shows whether the collision monitor is installed, the ESP32 is present and the supplier stack is running.

More robot tools (VNC desktop, demo/development mode switch, keyboard teleop, sensor tests) are in
[`tools/README.md`](../tools/README.md).

## 5. Prepare the robot (once)

The supplier stack is already there. Two things to check **on the robot** (`tools/acrux shell`):

```bash
ros2 pkg list | grep collision_monitor      # our safety layer needs it; if missing:
sudo apt install ros-humble-nav2-collision-monitor
ls ~/fastdds_udp.xml                        # needed by tools/acrux ros; if missing, from the laptop:
#   tools/acrux push tools/fastdds_udp.xml fastdds_udp.xml
```

Copy the mission files to the robot (for the safety layer and localization launch files). `deploy` skips
`.git`, `vendor/`, `media/` and the venv:

```bash
tools/acrux deploy                          # laptop -> robot ~/waypoint_mission/
```

Then answer the open questions about the real robot before trusting the mission: run
`python3 lab_preflight.py` on the laptop and fill in [`GUIDE.md`](../GUIDE.md) §14 (who owns `map → odom`,
the real `cmd_vel` chain, RealSense).

## 6. Simulation (no robot)

> The Gazebo run in `media/` (all 4 waypoints and home, 2026-11-09) used the supplier's sim packages plus
> **three sim-only fixes** that were made in a scratch workspace and not kept. The exact commands were not
> recorded either. The steps below are rebuilt from the notes in `media/PROGRESS.md`. Treat them as a
> starting point and report what differs in an issue.

```bash
scripts/install.sh --sim                     # builds ~/acrux_sim_ws from a copy of vendor/acrux
```

Apply the fixes **in `~/acrux_sim_ws/src/`** (the copy), never in `vendor/`:

| File (in `~/acrux_sim_ws/src/`) | Change | Why |
|---|---|---|
| `acrux_description/urdf/acrux.gazebo` | `<publish_odom>` and `<publish_odom_tf>` → `true` | otherwise Nav2 has no odometry in sim |
| `acrux_navigation/config/nav2_params.yaml` | AMCL `base_frame_id: "base_footprint"` → `"base_link"` | the URDF has no `base_footprint` |
| `acrux_navigation/config/nav2_params.yaml` | AMCL `robot_model_type: "differential"` → `"nav2_amcl::DifferentialMotionModel"` | Humble's plugin name |

Rebuild (`cd ~/acrux_sim_ws && colcon build --symlink-install`), then in each terminal, from the repo root:

```bash
source /opt/ros/humble/setup.bash; source ~/acrux_sim_ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1                  # the sim must never reach the real robot on the same Wi-Fi

NAV=$(ros2 pkg prefix acrux_navigation)/share/acrux_navigation

ros2 launch acrux_gazebo spawn_robot.launch.py                                   # 1: Gazebo room2 world + robot
ros2 launch launch/localization.launch.py map:=$NAV/maps/room2.yaml use_sim_time:=True   # 2: map_server + AMCL
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=True \
     params_file:=$NAV/config/nav2_params.yaml                                    # 3: Nav2 planner/controller
python3 mission_node.py --sim --count 4 --waypoints waypoints_sim.yaml \
        --allow-unsurveyed --set-initial-pose                                    # 4: the mission
```

Do **not** use the supplier's `navigation.launch.py` for this. It starts only a `map_server`, and its default map
(`acrux_bringup/maps/room.yaml`) does not exist. If Nav2's behavior server fails on the supplier params
(they use Galactic-era `nav2_recoveries` names, GUIDE §14 item 1), try `params_file:=tools/nav2_dev_params.yaml`.

**Check:** `scripts/doctor.sh sim`. In terminal 3, press `y` at each waypoint; the run should end with
`Home. Mission complete.` like [`media/mission-run.log`](../media/mission-run.log).

## 7. Real run

Follow [`GUIDE.md`](../GUIDE.md) §10 (make the map, survey the spots) and §11 (event-day runbook). In short:

1. Make a map and survey home + 4 spots: GUI map panel, or `python3 survey_spots.py --spots 4`.
2. Start the safety layer **on the robot** with the real `cmd_vel` topic names (GUIDE §7):
   `ros2 launch ~/waypoint_mission/launch/safety.launch.py cmd_vel_in:=<nav2 output> cmd_vel_out:=cmd_vel`
3. On the laptop: `scripts/doctor.sh` (all PASS), then
   `python3 mission_node.py --count 3 --waypoints waypoints_surveyed.yaml` (or the GUI's mission panel).

`mission_node.py` refuses to drive the real robot while the waypoints file says `surveyed: false`.

**Safety:** the GUI E-STOP is software and depends on Wi-Fi and this laptop. **Keep a person at the robot's
physical power switch.** Clear the floor and lift the wheels for the first motion test (`tools/README.md` §5).

## 8. Run the tests

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest -q        # 87 tests, no ROS needed
```

The same tests run on every push in GitHub Actions (`.github/workflows/ci.yml`).

## Something wrong?

1. `scripts/doctor.sh` (or `scripts/doctor.sh sim`): fix the first FAIL, re-run.
2. [`TROUBLESHOOTING.md`](TROUBLESHOOTING.md) and [`tools/README.md`](../tools/README.md) §7.
3. Still stuck: open a GitHub issue with the **Setup problem** template and paste
   `scripts/doctor.sh --report doctor-report.txt`. It holds no passwords.
