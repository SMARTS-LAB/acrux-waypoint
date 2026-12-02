# Troubleshooting

Run `scripts/doctor.sh` first (`scripts/doctor.sh sim` for the simulation). Most problems below show up
there as a FAIL line with the fix next to it. Robot-side problems (RealSense, permissions, apt keys, DDS
between Linux users) are in [`tools/README.md`](../tools/README.md) §7. Everything here was actually hit.

## The laptop sees no robot topics

`ros2 topic list` shows only `/parameter_events` and `/rosout`.

1. Same Wi-Fi? `ping 192.168.0.110`.
2. Same `ROS_DOMAIN_ID` in **every** terminal as the robot (default 0; `ACRUX_ROS_DOMAIN_ID` in `tools/acrux.env`)?
3. `ROS_LOCALHOST_ONLY=1` left over from the simulation? `unset ROS_LOCALHOST_ONLY`.
4. Is the robot in **development mode** with nothing started? `tools/dev-mode.sh status`; start drivers from the GUI.
5. WSL2: its default NAT blocks DDS multicast. Use native Ubuntu or WSL2 mirrored networking (GUIDE §3).
6. Laptop firewall: `sudo ufw status`.

## Topics are listed but carry no data

FastDDS shared memory fails between different Linux users (the supplier stack runs as `rigbetel-labs`). On the
robot use the UDP-only profile: `export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/fastdds_udp.xml` (`tools/acrux ros` does
this for you).

## `mission_node.py` refuses to start: waypoints not surveyed

On purpose: `waypoints.yaml` has placeholder spots (`surveyed: false`). Survey the real spots (GUI map panel, or
`python3 survey_spots.py --spots 4`) and use that file. `--allow-unsurveyed` is for the simulation only.

## `mission_node.py` doesn't react to the keyboard

It was started with `ros2 launch`, which does not forward the keyboard. Start it directly:
`python3 mission_node.py --count 3`. Commands can also be published to `/waypoint/command`.

## SSH asks for a password every time, or `Permission denied (publickey)`

Run `tools/setup-key.sh` once (it installs `~/.ssh/acrux_ed25519` on the robot). Check permissions:
`chmod 600 ~/.ssh/acrux_ed25519`.

## `sudo: a terminal is required`

Robot-side `sudo` needs a TTY. Run the tool from a real terminal (not from an IDE runner), or use the GUI,
which asks for the sudo password once and keeps it in memory only.

## `/usr/bin/env: 'bash\r': No such file or directory`

The tools have Windows line endings: the repo was cloned on Windows and copied over. Clone on Ubuntu, or in the
clone: `git config core.autocrlf false && git rm -r --cached -q . && git reset --hard`.

## Gazebo: the robot doesn't localise / Nav2 has no odometry

Apply the three sim-only fixes in [`SETUP.md`](SETUP.md) step 6 inside `~/acrux_sim_ws/src` and rebuild.

## Nav2 behavior server fails to load plugins

The supplier's `nav2_params.yaml` uses Galactic-era `nav2_recoveries` names. Try `tools/nav2_dev_params.yaml`.

## Pushing files to the robot takes forever

Use `tools/acrux deploy`, which skips `.git`, `vendor/`, `media/` and the venv. Plain `tools/acrux push ./`
copies all of it.
