#!/usr/bin/env bash
# install.sh - install what the Acrux waypoint mission needs on the LAPTOP, then run the doctor.
#
#   scripts/install.sh            # Ubuntu 22.04: ROS 2 Humble + Nav2 commander + Python libs + test venv
#   scripts/install.sh --sim      # ... plus Gazebo + a sim workspace (~/acrux_sim_ws) built from vendor/acrux
#   options:  --yes   do not ask before each step
#
# The Acrux robot itself needs nothing from here: it ships with Ubuntu 22.04 + Humble and the supplier
# stack. The doctor checks it over SSH. (One robot-side package, the collision monitor, is listed in
# docs/SETUP.md step 5.)
# Safe to run again: every step checks first and skips what is already there. Uses sudo for apt only.
# It never edits ~/.bashrc; it prints the lines to add.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SIM=0; YES=0
for a in "$@"; do
  case "$a" in
    --sim) SIM=1 ;;
    --yes|-y) YES=1 ;;
    -h|--help) sed -n '2,13p' "$0"; exit 0 ;;
    *) echo "unknown argument: $a (try --help)" >&2; exit 2 ;;
  esac
done
SIM_WS="${ACRUX_SIM_WS:-$HOME/acrux_sim_ws}"

step() { printf '\n\033[1m==> %s\033[0m\n' "$1"; }
ok()   { printf '    ok: %s\n' "$1"; }
die()  { printf '\n\033[31mSTOP: %s\033[0m\n' "$1" >&2; exit 1; }
ask()  { [ $YES = 1 ] && return 0; read -r -p "    $1 [Y/n] " r; [ -z "$r" ] || [[ "$r" =~ ^[Yy] ]]; }
apt_missing() { local p m=(); for p in "$@"; do dpkg -s "$p" >/dev/null 2>&1 || m+=("$p"); done; echo "${m[*]:-}"; }
apt_install() {
  local m; m="$(apt_missing "$@")"
  if [ -z "$m" ]; then ok "already installed: $*"; return 0; fi
  echo "    to install: $m"
  ask "install them now?" || die "skipped; install them by hand: sudo apt install $m"
  # shellcheck disable=SC2086
  sudo apt-get install -y $m
}

# ------------------------------------------------------------------ 0. right OS?
step "Checking the operating system"
[ -r /etc/os-release ] || die "cannot read /etc/os-release; this needs Ubuntu 22.04"
# shellcheck disable=SC1091
. /etc/os-release
[ "${ID:-}" = ubuntu ] || die "this is ${PRETTY_NAME:-unknown}, not Ubuntu. Acrux runs ROS 2 Humble, which needs Ubuntu 22.04."
[ "${VERSION_ID:-}" = 22.04 ] || die "this is Ubuntu ${VERSION_ID:-?}. The laptop must run the robot's distro: Humble = Ubuntu 22.04."
ok "Ubuntu $VERSION_ID ($VERSION_CODENAME), $(uname -m) -> ROS 2 Humble"

# ------------------------------------------------------------------ 1. ROS 2 apt source
step "ROS 2 Humble apt repository"
if [ -f /etc/apt/sources.list.d/ros2.sources ] || [ -f /etc/apt/sources.list.d/ros2.list ] || dpkg -s ros2-apt-source >/dev/null 2>&1; then
  ok "ROS 2 apt source already configured"
else
  ask "add the official ROS 2 apt source (docs.ros.org Humble install guide)?" || die "ROS 2 apt source is required"
  sudo apt-get update
  sudo apt-get install -y software-properties-common curl
  sudo add-apt-repository -y universe
  ver="$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | awk -F'"' '{print $4}')"
  [ -n "$ver" ] || die "could not read the ros-apt-source release from GitHub (offline? rate-limited?). See docs/SETUP.md step 2 to do it by hand."
  tmp="$(mktemp -d)"
  curl -fsSL -o "$tmp/ros2-apt-source.deb" \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.${VERSION_CODENAME}_all.deb"
  sudo dpkg -i "$tmp/ros2-apt-source.deb"; rm -rf "$tmp"
  ok "ROS 2 apt source $ver added"
fi
sudo apt-get update

# ------------------------------------------------------------------ 2. packages
step "ROS 2 Humble desktop + Nav2 Python commander"
apt_install ros-humble-desktop ros-humble-nav2-simple-commander ros-humble-nav2-msgs ros-humble-rmw-fastrtps-cpp \
            python3-colcon-common-extensions python3-rosdep
step "System Python libraries (mission_node.py and the GUI run on /usr/bin/python3)"
apt_install python3-yaml python3-numpy python3-tk python3-pil python3-pil.imagetk python3-venv python3-pip
step "Tools (SSH to the robot, file sync, VNC viewer)"
apt_install openssh-client rsync iputils-ping git tigervnc-viewer
if [ $SIM = 1 ]; then
  step "Gazebo Classic + Nav2 + Cartographer for the simulation"
  apt_install ros-humble-gazebo-ros-pkgs ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-xacro \
              ros-humble-robot-state-publisher ros-humble-joint-state-publisher ros-humble-cartographer-ros
fi

# ------------------------------------------------------------------ 3. rosdep
step "rosdep"
if ls /etc/ros/rosdep/sources.list.d/*.list >/dev/null 2>&1; then ok "rosdep already initialised"; else sudo rosdep init; fi
rosdep update >/dev/null && ok "rosdep database updated"

# ------------------------------------------------------------------ 4. sim workspace
if [ $SIM = 1 ]; then
  step "Simulation workspace $SIM_WS (a COPY of three supplier packages, so vendor/ stays untouched)"
  mkdir -p "$SIM_WS/src"
  for p in acrux_description acrux_gazebo acrux_navigation; do
    if [ -d "$SIM_WS/src/$p" ]; then ok "$p already copied (not overwritten: it may hold your sim fixes)"
    else cp -r "$ROOT/vendor/acrux/$p" "$SIM_WS/src/$p"; ok "copied $p"; fi
  done
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  set -u
  rosdep install --from-paths "$SIM_WS/src" --ignore-src -r -y
  (cd "$SIM_WS" && colcon build --symlink-install)
  ok "sim workspace built. Apply the 3 sim-only fixes in docs/SETUP.md step 6 before driving in Gazebo."
fi

# ------------------------------------------------------------------ 5. venv for the tests
step "Python venv for the tests (.venv)"
if [ ! -x "$ROOT/.venv/bin/python" ]; then env -u PYTHONPATH /usr/bin/python3 -m venv "$ROOT/.venv"; fi
"$ROOT/.venv/bin/pip" install -q --upgrade pip
"$ROOT/.venv/bin/pip" install -q -r "$ROOT/requirements.txt"
ok ".venv ready ($("$ROOT/.venv/bin/python" --version))"
chmod +x "$ROOT"/scripts/*.sh "$ROOT"/tools/*.sh "$ROOT"/tools/acrux "$ROOT"/tools/*.py 2>/dev/null || true

# ------------------------------------------------------------------ 6. shell setup hint + doctor
step "Add these lines to ~/.bashrc yourself (this script does not edit it)"
cat <<'EOF'
    source /opt/ros/humble/setup.bash
    export ROS_DOMAIN_ID=0          # must match the robot: ACRUX_ROS_DOMAIN_ID in tools/acrux.env
EOF
[ $SIM = 1 ] && echo "    # for the simulation terminals only:  source ~/acrux_sim_ws/install/setup.bash; export ROS_LOCALHOST_ONLY=1"

step "Running the doctor"
if [ $SIM = 1 ]; then DROLE=sim; else DROLE=laptop; fi
if "$ROOT/scripts/doctor.sh" "$DROLE" --no-network; then
  echo; echo "Install finished and the doctor is happy. Next: docs/SETUP.md step 4 (robot) or step 6 (simulation)."
else
  echo
  echo "Install steps finished, but the doctor reports FAIL lines above."
  [ "$DROLE" = laptop ] && echo "A missing SSH key (section 7) is expected until docs/SETUP.md step 4 (tools/setup-key.sh)."
  echo "Fix the rest, open a NEW terminal (so ~/.bashrc is read), and re-run: scripts/doctor.sh $DROLE"
fi
