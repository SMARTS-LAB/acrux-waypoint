# How this project was built

The commit history in this repo is the **real history**. The project was developed inside a larger course
workspace (`ROS_LAB`, first as `tools/acrux/` + `practice/acrux_greeter/`, later `waypoint_mission/`) and moved here
with `git filter-repo`. That kept only this project's files and kept every commit's original date, message and
author, including the original pull-request merges (#2 and #3, from the ROS_LAB repo). `git log --stat` shows
each step. The dated narrative is in [`LAB-RECORD.md`](../LAB-RECORD.md) §4.

Author: **kl mithunvel**. Built with AI pair-programming (Anthropic's Claude), which is why commits carry
`Co-Authored-By` lines. The robot work, decisions and lab tests were done on the real Acrux.

## Timeline

| Date | Stage | What happened | Commit(s) |
|---|---|---|---|
| 2026-10-12 | **Remote access first** | SSH CLI (`tools/acrux`), VNC tunnel, demo/development mode switch for the right Linux user, clamped WASD teleop with a deadman. Be able to work on the robot without sitting at it | `cc54b83`, `db10ea6` |
| 2026-10-12 | **Requirements + plan** | Requirements agreed; the supplier source was read (Nav2 params, bringup, Cartographer). Findings: 0.76 × 0.80 m footprint, no AMCL with a saved map, no collision monitor, unknown `cmd_vel` chain | `e2e6263` |
| 2026-10-12 | **Design + tests** | Pure-Python state machine (`mission.py`, no ROS), config validation, ROS adapter, collision-monitor safety layer on the robot. 60 tests | `e2e6263` |
| 2026-10-13 | **Merged** | Remote tooling and mission merged as PRs | `c0800af`, `40ded14` |
| 2026-10-13 | **Lab tooling** | Read-only preflight check of the open items, spot survey from `/amcl_pose`, AMCL launch file | `489f8ef` |
| 2026-10-14 | **Control panel** | One GUI: E-STOP, camera, LiDAR, map, mission commands, robot jobs, dev-mode SLAM (Cartographer) and Nav2, home/waypoint spot placement. 11 commits in one day, each fixing what the last test showed | `27168bb` … `3a250a0` |
| 2026-10-15 | **Sensor bring-up** | LiDAR start clears stale launches and fails loudly | `f56ac11` |
| 2026-10-18 | **Reorganised** | Everything into one folder; "guest/greeter" renamed to neutral "waypoint" terms; lab record + manual | `d49ca06` |
| 2026-10-26 | **Merged** | GUI ported to the new layout, merged as PR #3 | `64d8e40`, `2e827d1` |
| 2026-10-27 | **Lab results** | Open items answered on the robot (Humble, commander present, collision monitor installed) | `f420550` |
| 2026-11-09 | **Gazebo run** | Full mission in simulation: 4 waypoints, wait at each, home. Screenshots, video and log in `media/` | `eec181c` |
| 2026-12-02 | **Published** | Moved to this repo; supplier code vendored; setup guide, installer, doctor, CI and issue templates added | the PRs after the history |

## Engineering choices worth asking about

- **Brain without ROS.** `mission.py` decides everything and has no ROS imports, so all its paths (1–4 waypoints,
  retry, blocked, skip, pause, home from any state, abort) are unit-tested on any PC. `mission_node.py` only
  translates between it and Nav2.
- **A human says "yes".** The robot never guesses: `--count` has no default, it waits at every waypoint until the
  operator confirms, and "n"/"no" are deliberately *not* aliases for "yes".
- **Refuse unsafe input.** It will not drive a real robot on placeholder coordinates (`surveyed: false`).
- **Safety does not depend on Wi-Fi.** Layers: Nav2 costmaps (LiDAR + RealSense) → speed cap → collision monitor
  **on the robot** → operator pause/home/quit → a person at the power switch. The stop box is front-only, because a
  full ring would also block reversing out of a tight spot.
- **Respect the supplier stack.** It runs as another Linux user; our tools act on that user correctly
  (`dev-mode.sh`) instead of editing the supplier's scripts. Supplier problems are documented, not patched.

## Reading the history

```bash
git log --reverse --stat              # every step, oldest first
git log --graph --oneline             # the original PR branches and merges
git log --follow -p -- mission.py     # how the state machine evolved (incl. the greeter -> waypoint rename)
```
