# Source of `vendor/acrux/`

This folder is the **robot supplier's own code** for the Acrux robot, copied unchanged so the waypoint
mission can be read next to the stack it drives. Nothing in this folder was written or edited by us (except
this `SOURCE.md`).

| | |
|---|---|
| Original author | RigBetel Labs — <https://github.com/rigbetellabs/acrux> |
| Supplied to the lab by | VEEROBOT — <https://github.com/VEEROBOT/acrux> (a copy of the above, via `VEEROBOT-ROSBOTS/acrux`) |
| Branch | `ros2-humble` (the default) |
| Commit copied | `c8092f49705354673877ca895a8f2a46de0637c1` (2024-05-08, "Update README.md") |
| How it was copied | `git -C acrux archive c8092f4 \| tar -x -C vendor/acrux` — byte-for-byte the upstream tree |
| Copied on | 2026-12-02 |

## License: none declared upstream

Neither upstream repository has a `LICENSE` file, GitHub reports no license for either, and every
`package.xml` says `<license>TODO: License declaration</license>`. **No license is granted here either.**
This copy is kept for reference and attribution, as part of a university lab course that uses the robot. All
rights stay with RigBetel Labs. If you are the owner and want it removed or licensed differently, open an issue.

The repository's top-level `LICENSE` covers **only our own code** outside `vendor/`. It does not apply to
anything in this folder.

## How the mission uses it

The mission code does **not** import this code. It talks to the stack running on the robot over ROS 2
(`/navigate_to_pose`, `/amcl_pose`, `/scan`, `/cmd_vel`, …). On the robot the built stack lives in
`/home/rigbetel-labs/ros2_ws` and is started by the supplier's autostart service (see `tools/README.md`).
`tools/acrux sync` can copy this folder to the robot's `~/ros2_ws/src/acrux`. The Gazebo simulation in
`docs/SETUP.md` builds `acrux_description`, `acrux_gazebo` and `acrux_navigation` from here.

## Refreshing

Re-copy from a newer upstream commit with the same `git archive` command, update the table above, and commit
it as its own commit ("Update vendored acrux to <sha>").
