#!/usr/bin/env bash
# doctor.sh - check that this laptop is set up correctly for the Acrux waypoint mission.
#
#   scripts/doctor.sh                 # = laptop: Ubuntu 22.04 + Humble laptop that drives the real Acrux
#   scripts/doctor.sh sim             # laptop checks + Gazebo simulation (no robot needed)
#   options:  --no-network            skip ping / SSH / DDS checks against the robot
#             --tests                 also run the pytest suite
#             --report FILE           also write a plain-text report (attach it to a GitHub issue)
#
# The robot itself is checked FROM the laptop over SSH (section 8): Acrux runs the supplier's stack as
# another Linux user, so there is nothing of ours to install on it.
# Prints one line per check: PASS / WARN / FAIL / SKIP, with a "fix:" hint for anything not PASS.
# Exit code: 0 = no FAIL, 1 = at least one FAIL, 2 = bad usage. Read-only: it changes nothing.
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROLE=laptop; NETWORK=1; RUN_TESTS=0; REPORT=""
while [ $# -gt 0 ]; do
  case "$1" in
    laptop|sim) ROLE="$1" ;;
    --no-network) NETWORK=0 ;;
    --tests) RUN_TESTS=1 ;;
    --report) REPORT="${2:-}"; [ -n "$REPORT" ] || { echo "--report needs a file name" >&2; exit 2; }; shift ;;
    -h|--help) sed -n '2,14p' "$0"; exit 0 ;;
    *) echo "unknown argument: $1 (try --help)" >&2; exit 2 ;;
  esac
  shift
done
[ "$ROLE" = sim ] && NETWORK=0     # the simulation never talks to the robot
WANT_VER=22.04; DISTRO=humble       # the laptop AND the Acrux robot both run Ubuntu 22.04 + Humble

# ---------------------------------------------------------------- output helpers
if [ -t 1 ]; then G=$'\e[32m'; Y=$'\e[33m'; R=$'\e[31m'; D=$'\e[2m'; B=$'\e[1m'; N=$'\e[0m'; else G=; Y=; R=; D=; B=; N=; fi
NPASS=0; NWARN=0; NFAIL=0; NSKIP=0; LOG=""
out()     { printf '%s\n' "$1"; LOG+="$2"$'\n'; }
section() { out "" ""; out "${B}== $1${N}" "== $1"; }
pass()    { NPASS=$((NPASS+1)); out "  ${G}PASS${N}  $1" "  PASS  $1"; }
skip()    { NSKIP=$((NSKIP+1)); out "  ${D}SKIP  $1${N}" "  SKIP  $1"; }
warn()    { NWARN=$((NWARN+1)); out "  ${Y}WARN${N}  $1" "  WARN  $1"; [ -n "${2:-}" ] && out "        ${D}fix: $2${N}" "        fix: $2"; return 0; }
fail()    { NFAIL=$((NFAIL+1)); out "  ${R}FAIL${N}  $1" "  FAIL  $1"; [ -n "${2:-}" ] && out "        ${D}fix: $2${N}" "        fix: $2"; return 0; }
have()    { command -v "$1" >/dev/null 2>&1; }

# read one key from tools/acrux.env WITHOUT sourcing it (it holds no secrets, but this script never executes config)
ENVF="$ROOT/tools/acrux.env"
getv() { grep -E "^$1=" "$ENVF" 2>/dev/null | head -n1 | cut -d= -f2- | sed -e 's/[[:space:]]*#.*$//' -e 's/^["'\'']//' -e 's/["'\'']$//' -e 's/[[:space:]]*$//'; }
expand_home() { local p="${1/#\~/$HOME}"; printf '%s' "${p/#\$HOME/$HOME}"; }

OS_ID=""; OS_VER=""; OS_NAME="unknown"
if [ -r /etc/os-release ]; then
  # shellcheck disable=SC1091
  . /etc/os-release; OS_ID="${ID:-}"; OS_VER="${VERSION_ID:-}"; OS_NAME="${PRETTY_NAME:-$OS_ID $OS_VER}"
fi
ARCH="$(uname -m)"
head_line="  $(date '+%Y-%m-%d %H:%M %Z')  |  $OS_NAME  |  $ARCH  |  repo $(git -C "$ROOT" describe --always --dirty 2>/dev/null || echo 'not a git checkout')"
out "${B}acrux-waypoint doctor${N}  role=$ROLE" "acrux-waypoint doctor  role=$ROLE"
out "$head_line" "$head_line"

# ---------------------------------------------------------------- 1. operating system
section "1. Operating system"
if [ "$OS_ID" != "ubuntu" ]; then
  fail "not Ubuntu ($OS_NAME)" "use Ubuntu $WANT_VER: ROS 2 Humble (what Acrux runs) is built only for it"
elif [ "$OS_VER" = "$WANT_VER" ]; then
  pass "Ubuntu $OS_VER (ROS 2 Humble, same as the Acrux robot)"
else
  fail "Ubuntu $OS_VER, need $WANT_VER" "Acrux runs Humble; the laptop must run the SAME distro (Humble = Ubuntu 22.04)"
fi
[ "$ARCH" = "x86_64" ] && pass "x86_64 laptop" || warn "arch $ARCH" "untested; the project was built on an x86_64 laptop"
if grep -qi microsoft /proc/version 2>/dev/null; then
  if [ "$ROLE" = sim ]; then warn "running inside WSL" "the simulation works in WSL2 with WSLg; Gazebo may be slow"
  else warn "running inside WSL" "WSL2's default NAT blocks DDS multicast (empty 'ros2 topic list'). Use native Ubuntu, or WSL2 mirrored networking (GUIDE.md section 3)"; fi
fi
case "${LANG:-}${LC_ALL:-}" in
  *UTF-8*|*utf8*) pass "UTF-8 locale" ;;
  *) warn "locale is not UTF-8 (LANG=${LANG:-unset})" "sudo locale-gen en_US en_US.UTF-8 && sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8, then log out and in" ;;
esac

# ---------------------------------------------------------------- 2. ROS 2
section "2. ROS 2 Humble"
ROS_SETUP="/opt/ros/$DISTRO/setup.bash"; ROS_OK=0
if [ -f "$ROS_SETUP" ]; then pass "ROS 2 Humble installed ($ROS_SETUP)"; ROS_OK=1
else fail "ROS 2 Humble not installed" "scripts/install.sh   (or docs/SETUP.md step 2)"; fi
if [ -z "${ROS_DISTRO:-}" ]; then
  warn "ROS is not sourced in this shell" "add 'source $ROS_SETUP' to ~/.bashrc (the doctor sources it itself for the checks below)"
elif [ "$ROS_DISTRO" != "$DISTRO" ]; then
  fail "this shell has ROS_DISTRO=$ROS_DISTRO, need $DISTRO" "remove the other distro's 'source' line from ~/.bashrc and open a new terminal"
else pass "ROS sourced in this shell (ROS_DISTRO=$ROS_DISTRO)"; fi

SIM_WS="${ACRUX_SIM_WS:-$HOME/acrux_sim_ws}"
if [ $ROS_OK = 1 ]; then
  set +u
  # shellcheck disable=SC1090
  source "$ROS_SETUP"
  # shellcheck disable=SC1090,SC1091
  [ "$ROLE" = sim ] && [ -f "$SIM_WS/install/setup.bash" ] && source "$SIM_WS/install/setup.bash"
  set -u
fi
pkg_found() { local p IFS=:; for p in ${AMENT_PREFIX_PATH:-/opt/ros/$DISTRO}; do [ -f "$p/share/$1/package.xml" ] && return 0; done; return 1; }
check_pkgs() {  # check_pkgs "<fix hint>" pkg...
  local hint="$1"; shift; local p missing=()
  for p in "$@"; do pkg_found "$p" || missing+=("$p"); done
  if [ ${#missing[@]} -eq 0 ]; then pass "ROS packages: $*"; else fail "missing ROS packages: ${missing[*]}" "$hint"; fi
}
if [ $ROS_OK = 1 ]; then
  check_pkgs "sudo apt install ros-humble-ros-base" rclpy std_msgs geometry_msgs nav_msgs sensor_msgs action_msgs tf2_ros launch_ros
  check_pkgs "sudo apt install ros-humble-nav2-simple-commander ros-humble-nav2-msgs" nav2_simple_commander nav2_msgs
  pkg_found rmw_fastrtps_cpp && pass "rmw_fastrtps_cpp (the robot's DDS)" || fail "rmw_fastrtps_cpp missing" "sudo apt install ros-humble-rmw-fastrtps-cpp"
  pkg_found rviz2 && pass "rviz2 (watch the map and robot)" || warn "rviz2 missing (GUI 'RViz2' button and map watching)" "sudo apt install ros-humble-rviz2"
  if [ "$ROLE" = sim ]; then
    check_pkgs "scripts/install.sh --sim" gazebo_ros gazebo_plugins xacro robot_state_publisher joint_state_publisher nav2_bringup nav2_amcl nav2_map_server
    check_pkgs "build the sim workspace: scripts/install.sh --sim (docs/SETUP.md step 6)" acrux_description acrux_gazebo acrux_navigation
  fi
else
  skip "ROS package checks (ROS 2 Humble not installed)"
fi

# ---------------------------------------------------------------- 3. Python
section "3. Python (mission_node.py and the GUI run on /usr/bin/python3, NOT the venv)"
PY=/usr/bin/python3
if [ -x "$PY" ]; then
  pass "$($PY --version 2>&1) at $PY"
  py_mod() {  # py_mod <import> <fix> [label]
    local err
    if err="$(cd "$ROOT" && $PY -c "import $1" 2>&1)"; then pass "import ${3:-$1}"
    else fail "import ${3:-$1} failed: $(printf '%s' "$err" | tail -n1)" "$2"; fi
  }
  py_mod yaml "sudo apt install python3-yaml" PyYAML
  py_mod numpy "sudo apt install python3-numpy"
  py_mod tkinter "sudo apt install python3-tk"
  py_mod "PIL.ImageTk" "sudo apt install python3-pil python3-pil.imagetk" "PIL.ImageTk (GUI camera/map panels)"
  if [ $ROS_OK = 1 ]; then
    py_mod rclpy "re-run scripts/install.sh" "rclpy (with ROS sourced)"
    py_mod "nav2_simple_commander.robot_navigator" "sudo apt install ros-humble-nav2-simple-commander" "nav2_simple_commander (Nav2 goals)"
  fi
  if err="$(cd "$ROOT" && $PY -c 'import waypoint_config as w; c = w.load_config(); print(len(c.waypoints))' 2>&1)"; then
    pass "waypoints.yaml loads and validates ($(tail -n1 <<<"$err") waypoints)"
  else
    fail "waypoints.yaml does not load: $(printf '%s' "$err" | tail -n1)" "fix the field named above in waypoints.yaml (max 4 waypoints)"
  fi
else
  fail "/usr/bin/python3 not found" "sudo apt install python3"
fi

# ---------------------------------------------------------------- 4. this repo
section "4. Repository files"
for f in mission.py mission_node.py waypoint_config.py waypoints.yaml tools/acrux tools/acrux.env tools/acrux_gui.py config/collision_monitor.yaml vendor/acrux/SOURCE.md; do
  [ -e "$ROOT/$f" ] && pass "$f" || fail "$f missing" "git -C '$ROOT' status   (re-clone if files were deleted)"
done
if grep -qE '^surveyed:[[:space:]]*true' "$ROOT/waypoints.yaml" 2>/dev/null; then pass "waypoints.yaml is surveyed (real spots)"
else
  if [ "$ROLE" = sim ]; then pass "waypoints.yaml not surveyed (fine for the sim: use waypoints_sim.yaml)"
  else warn "waypoints.yaml has PLACEHOLDER spots (surveyed: false); mission_node.py will refuse the real robot" "survey the spots: survey_spots.py or the GUI map (docs/SETUP.md step 7)"; fi
fi
scripts=("$ROOT"/scripts/*.sh "$ROOT"/tools/*.sh "$ROOT"/tools/acrux)
crlf=""; noexec=""
for f in "${scripts[@]}"; do
  [ -f "$f" ] || continue
  grep -q $'\r' "$f" && crlf+=" ${f#"$ROOT"/}"
  [ -x "$f" ] || noexec+=" ${f#"$ROOT"/}"
done
[ -z "$crlf" ] && pass "scripts have Linux (LF) line endings" \
  || fail "Windows (CRLF) line endings in:$crlf" "git config core.autocrlf false && git rm -r --cached -q . && git reset --hard"
[ -z "$noexec" ] && pass "scripts are executable" || warn "not executable:$noexec" "chmod +x scripts/*.sh tools/*.sh tools/acrux tools/*.py"
if [ -x "$ROOT/.venv/bin/python" ]; then
  "$ROOT/.venv/bin/python" -c 'import pytest, yaml' 2>/dev/null && pass ".venv has pytest + PyYAML" \
    || fail ".venv is missing packages" "$ROOT/.venv/bin/pip install -r $ROOT/requirements.txt"
else
  warn "no .venv (only needed for the tests)" "python3 -m venv .venv && .venv/bin/pip install -r requirements.txt"
fi

# ---------------------------------------------------------------- 5. tools
section "5. Tools"
for t in ssh ssh-copy-id rsync ping; do
  if have "$t"; then pass "$t"; else
    case "$t" in ping) fail "ping not found" "sudo apt install iputils-ping" ;; rsync) fail "rsync not found" "sudo apt install rsync" ;;
                 *) fail "$t not found" "sudo apt install openssh-client" ;; esac
  fi
done
if have vncviewer || have remmina; then pass "VNC viewer (tools/vnc.sh)"; else warn "no VNC viewer (only for tools/vnc.sh)" "sudo apt install tigervnc-viewer"; fi
if [ "$ROLE" = sim ]; then have gazebo && pass "gazebo" || fail "gazebo not found" "sudo apt install ros-humble-gazebo-ros-pkgs"; fi

# ---------------------------------------------------------------- 6. ROS network
section "6. ROS network settings"
WANT_DOMAIN="$(getv ACRUX_ROS_DOMAIN_ID)"; WANT_DOMAIN="${WANT_DOMAIN:-0}"
if [ "$ROLE" = sim ]; then
  [ "${ROS_LOCALHOST_ONLY:-0}" = 1 ] && pass "ROS_LOCALHOST_ONLY=1 (sim stays on this laptop)" \
    || warn "ROS_LOCALHOST_ONLY is not 1" "export ROS_LOCALHOST_ONLY=1 for the sim, so it can never talk to the real robot on the same Wi-Fi"
else
  case "${ROS_DOMAIN_ID:-0}" in
    "$WANT_DOMAIN") pass "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0 (unset)} matches tools/acrux.env" ;;
    *) fail "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-unset} but tools/acrux.env says $WANT_DOMAIN" "export ROS_DOMAIN_ID=$WANT_DOMAIN   (in EVERY terminal; must match the robot)" ;;
  esac
  [ "${ROS_LOCALHOST_ONLY:-0}" = 1 ] && fail "ROS_LOCALHOST_ONLY=1 (left over from the sim): the robot is invisible" "unset ROS_LOCALHOST_ONLY"
fi

# ---------------------------------------------------------------- 7. robot login
HOST=""; USER_=""; KEY=""
if [ "$ROLE" = laptop ]; then
  section "7. Robot login (tools/acrux.env + SSH key)"
  HOST="$(getv ACRUX_HOST)"; HOST="${HOST:-192.168.0.110}"
  USER_="$(getv ACRUX_USER)"; USER_="${USER_:-bot}"
  KEY="$(expand_home "$(getv ACRUX_KEY)")"; KEY="${KEY:-$HOME/.ssh/acrux_ed25519}"
  pass "robot $USER_@$HOST (from tools/acrux.env)"
  if [ -f "$KEY" ]; then
    pass "SSH key $KEY"
    kp="$(stat -c %a "$KEY" 2>/dev/null)"
    { [ "$kp" = 600 ] || [ "$kp" = 400 ]; } && pass "SSH key permissions $kp" || fail "SSH key permissions $kp (ssh will refuse it)" "chmod 600 $KEY"
  else
    fail "SSH key not found: $KEY" "tools/setup-key.sh   (creates it and installs it on the robot; asks the robot password once)"
  fi
fi

# ---------------------------------------------------------------- 8. reach the robot
if [ "$ROLE" = laptop ]; then
  section "8. Robot ($USER_@$HOST)"
  if [ $NETWORK = 0 ]; then
    skip "network checks (--no-network)"
  else
    if ping -c 2 -W 2 "$HOST" >/dev/null 2>&1; then pass "ping $HOST"
    else fail "no ping reply from $HOST" "same Wi-Fi as the robot? robot on? right ACRUX_HOST in tools/acrux.env?"; fi
    SSH=(ssh -i "$KEY" -o IdentitiesOnly=yes -o BatchMode=yes -o ConnectTimeout=6 -o StrictHostKeyChecking=accept-new "$USER_@$HOST")
    if [ -f "$KEY" ] && "${SSH[@]}" true 2>/dev/null; then
      pass "SSH key login works"
      # one round trip; each line is "key=value"
      remote="$("${SSH[@]}" '. /etc/os-release; echo "os=$VERSION_ID"
        echo "ros=$(ls /opt/ros 2>/dev/null | tr "\n" " ")"
        [ -d /opt/ros/humble/share/nav2_collision_monitor ] && echo cm=yes || echo cm=no
        [ -f ~/fastdds_udp.xml ] && echo udp=yes || echo udp=no
        [ -e /dev/esp ] && echo esp=yes || echo esp=no
        pgrep -u rigbetel-labs -f "ros2 launch" >/dev/null 2>&1 && echo stack=yes || echo stack=no' 2>/dev/null)"
      rv() { sed -n "s/^$1=//p" <<<"$remote"; }
      [ "$(rv os)" = 22.04 ] && pass "robot runs Ubuntu 22.04" || warn "robot runs Ubuntu '$(rv os)'" "Acrux ships with Ubuntu 22.04; ask the lab"
      case "$(rv ros)" in *humble*) pass "robot has ROS 2 Humble" ;; *) fail "robot ROS distros: '$(rv ros)'" "Acrux needs ROS 2 Humble (supplier image)" ;; esac
      [ "$(rv cm)" = yes ] && pass "robot has nav2_collision_monitor (our safety layer)" \
        || fail "nav2_collision_monitor missing on the robot" "on the robot: sudo apt install ros-humble-nav2-collision-monitor"
      [ "$(rv udp)" = yes ] && pass "robot has ~/fastdds_udp.xml (tools/acrux ros needs it)" \
        || warn "fastdds_udp.xml missing in the robot user's home" "tools/acrux push tools/fastdds_udp.xml fastdds_udp.xml   (without it topics show but carry no data across Linux users)"
      [ "$(rv esp)" = yes ] && pass "motor controller (ESP32) present at /dev/esp" || warn "/dev/esp missing" "ESP32 motor board unplugged or powered off?"
      [ "$(rv stack)" = yes ] && pass "supplier stack running (demo mode)" \
        || warn "supplier stack not running (development mode, or still booting)" "tools/dev-mode.sh status; start what you need from the GUI (tools/README.md)"
    else
      fail "SSH key login to $USER_@$HOST failed" "tools/setup-key.sh   (asks the robot password once), then retry"
    fi
    if [ $ROS_OK = 1 ] && have timeout; then
      topics="$(ROS_DOMAIN_ID="$WANT_DOMAIN" ROS_LOCALHOST_ONLY=0 timeout 20 ros2 topic list --no-daemon --spin-time 5 2>/dev/null)"
      miss_t=""; for t in /scan /cmd_vel /tf; do grep -qx "$t" <<<"$topics" || miss_t+=" $t"; done
      if [ -z "$topics" ] || [ "$(grep -vcxE '/parameter_events|/rosout' <<<"$topics")" = 0 ]; then
        warn "no robot topics on domain $WANT_DOMAIN" "stack down (development mode)? WSL2 NAT? firewall? wrong ACRUX_ROS_DOMAIN_ID? see docs/TROUBLESHOOTING.md"
      elif [ -n "$miss_t" ]; then
        warn "robot topics missing on domain $WANT_DOMAIN:$miss_t" "start the LiDAR / motor bridge (GUI Drivers box, or tools/sensor-test.sh start all)"
      else
        pass "DDS works: /scan /cmd_vel /tf visible on domain $WANT_DOMAIN"
      fi
    else
      skip "DDS topic check (needs ROS + 'timeout')"
    fi
  fi
fi

# ---------------------------------------------------------------- tests
if [ $RUN_TESTS = 1 ]; then
  section "9. Unit tests"
  if [ -x "$ROOT/.venv/bin/python" ]; then
    if res="$(cd "$ROOT" && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest -q 2>&1)"; then pass "pytest: $(tail -n1 <<<"$res")"
    else fail "pytest: $(tail -n1 <<<"$res")" "run: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest -q   and read the first failure"; fi
  else skip "pytest (no .venv)"; fi
fi

# ---------------------------------------------------------------- summary
out "" ""
summary="PASS $NPASS   WARN $NWARN   FAIL $NFAIL   SKIP $NSKIP"
if [ $NFAIL -gt 0 ]; then out "${R}${B}$summary  -> fix the FAIL lines first, top to bottom${N}" "$summary  -> NOT READY"
elif [ $NWARN -gt 0 ]; then out "${Y}${B}$summary  -> usable; read the WARN lines${N}" "$summary  -> READY with warnings"
else out "${G}${B}$summary  -> ready${N}" "$summary  -> READY"; fi
if [ -n "$REPORT" ]; then
  printf '%s' "$LOG" > "$REPORT" && echo "report written to $REPORT (paste it into a GitHub issue; it holds no passwords)"
fi
[ $NFAIL -eq 0 ]
