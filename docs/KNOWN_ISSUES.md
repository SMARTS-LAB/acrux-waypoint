# Known issues and what is not verified yet

Honest status as of **2026-11-09**. New problems go to
[GitHub Issues](https://github.com/SMARTS-LAB/acrux-waypoint/issues). The live checklist of open items is
[`GUIDE.md`](../GUIDE.md) §14; this page summarises it.

## Verified

| What | Where | When |
|---|---|---|
| Mission state machine, config validation, survey maths, preflight parsers (87 tests) | laptop / CI | every push |
| Full mission: 4 waypoints, wait for "yes" at each, return home (`media/mission-run.log`) | Gazebo room2 | 2026-11-09 |
| Robot runs **ROS 2 Humble**; `nav2_simple_commander` present on robot and lab laptop (Ubuntu 22.04) | real robot | 2026-10-13 |
| `nav2_collision_monitor` package installed on the robot | real robot | 2026-10-27 |
| SSH key login, sensor preflight; camera colour/depth/points ~14.5 Hz, LiDAR content OK, `/scan` 11.5 Hz, motor bridge up | real robot | 2026-11-02 |
| First motion test: `acrux drive 0.1 0 1.5`, both wheel tick counts rose ~194 / 193 then stayed flat | real robot | lab, see `tools/README.md` §5 |
| RealSense driver fixed (librealsense / camera package versions), expired ROS apt key replaced | real robot | 2026-10-12 |

## Not verified on the real robot

- [ ] **The mission itself has never run on the robot.** No real map, no surveyed spots: `waypoints.yaml` still
  has placeholder spots (`surveyed: false`), so `mission_node.py` refuses to drive.
- [ ] **Who owns `map → odom`** when navigating on a saved map. With `exploration:=False` nothing launches AMCL
  and Cartographer still runs in mapping mode (GUIDE §8). `launch/localization.launch.py` (AMCL + map_server)
  is written but **never run**.
- [ ] **The real `cmd_vel` chain** (Nav2 → smoother? → `/cmd_vel` → ESP32). The collision monitor must sit in it;
  the GUI preset assumes `cmd_vel_nav → cmd_vel`. Check with `ros2 topic info /cmd_vel -v`.
- [ ] **Collision monitor parameter names** on the installed Humble Nav2 (`max_points`, …). It has never been launched.
- [ ] **RealSense point cloud** stability and CPU cost while navigating.
- [ ] **Payload vs LiDAR plane**: does the load on top intrude into the scan?
- [ ] **`nav2_simple_commander` behaviour** (`goToPose` / `cancelTask`) as `mission_node.py` assumes. It worked in Gazebo; not yet on the robot.
- [ ] GUI: the demo/development switch with reboot + reconnect has **not** been run against the robot.
  `tools/vnc.sh` has not been run end to end.

## Known problems

- **Gazebo needs 3 sim-only fixes to the supplier packages** (odometry publishing, AMCL `base_frame_id`,
  AMCL motion-model name). They were applied in a scratch workspace for the 2026-11-09 run and not kept; the
  exact sim launch commands were not recorded either. [`SETUP.md`](SETUP.md) step 6 lists the fixes and a
  rebuilt sequence that has **not been re-run**.
- The supplier's `navigation.launch.py` starts only a `map_server`, and its default map
  (`acrux_bringup/maps/room.yaml`) does not exist.
- The supplier's `nav2_params.yaml` uses Galactic-era `nav2_recoveries` names on a Humble robot.
- The robot's LiDAR (X2) sees the front arc only, so reversing/backup behaviours are blind
  (`tools/nav2_dev_params.yaml` caps speed at 0.2 m/s / 0.6 rad/s).
- The supplier stack runs as another Linux user (`rigbetel-labs`), so FastDDS shared memory silently drops
  data between users. `tools/acrux ros` uses a UDP-only profile (`~/fastdds_udp.xml`); see `tools/README.md` §7.
- The GUI **E-STOP is software** (Wi-Fi + laptop dependent). Keep a person at the physical power switch.
- `sensor-test.sh` reports `/scan` as "NO DATA" (probably QoS best-effort), but the scan is fine.

## Supplier code

`vendor/acrux/` declares **no license** (see its `SOURCE.md`). Ask the supplier before reusing it elsewhere.
