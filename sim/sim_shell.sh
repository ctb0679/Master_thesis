#!/usr/bin/env bash
# Opens a clean shell for the Gazebo simulation, independent of ~/.bashrc.
#
#   bash <Master_thesis>/sim/sim_shell.sh
#
# Use it for EVERY terminal of the simulation (sim, navigation,
# interactive_search.py --sim, navbim_goto.py, ros2 commands). Why: ~/.bashrc
# may source other workspaces (on the IDAC PC it chains nupoor_ws, saurabh_ws,
# turtlebot3_ws and vrx_ws through navbim_ws/install/setup.bash). Then the
# simulation uses older Clearpath packages: the robot is spawned without its
# odometry TF publisher, odom -> base_link and map -> odom never appear, and the
# scripts fail with '"base_link" passed to lookupTransform ... does not exist'.
# It also fixes ROS_DOMAIN_ID and the DDS (Cyclone, see sim/config/cyclonedds.xml).
#
# Paths (nothing machine-specific is hard-coded):
#   thesis repo   = the folder above this script
#   navbim        = $NAVBIM_WS if set, else <thesis repo>/../navbim_ws
#   ROS           = $ROS_SETUP if set, else /opt/ros/jazzy/setup.bash
#   ROS domain    = $SIM_ROS_DOMAIN_ID if set, else 42
# e.g.  NAVBIM_WS=~/ws/navbim_ws bash sim/sim_shell.sh

THESIS_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
NAVBIM_WS=${NAVBIM_WS:-$(cd "$THESIS_DIR/.." && pwd)/navbim_ws}
ROS_SETUP=${ROS_SETUP:-/opt/ros/jazzy/setup.bash}
DOMAIN=${SIM_ROS_DOMAIN_ID:-42}

for f in "$ROS_SETUP" "$NAVBIM_WS/install/local_setup.bash"; do
  if [ ! -f "$f" ]; then
    echo "sim_shell.sh: $f not found (set ROS_SETUP / NAVBIM_WS, see the comments in this script)" >&2
    exit 1
  fi
done

RCFILE=$(mktemp /tmp/sim_shell_rc.XXXXXX)
cat > "$RCFILE" <<EOF
source "$ROS_SETUP"
source "$NAVBIM_WS/install/local_setup.bash"   # local_setup: navbim only, not the workspaces it was built on
export ROS_DOMAIN_ID=$DOMAIN
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$THESIS_DIR/sim/config/cyclonedds.xml"
cd "$THESIS_DIR"
PS1='(sim) \u@\h:\w\\$ '
echo "sim shell: ROS \$ROS_DISTRO + navbim ($NAVBIM_WS), domain \$ROS_DOMAIN_ID, \$RMW_IMPLEMENTATION"
EOF

# Keep only what a desktop session needs (GUI, sound, terminal); drop every
# ROS / Python / conda variable from the parent shell.
exec env -i \
  HOME="$HOME" USER="$USER" LOGNAME="$LOGNAME" SHELL=/bin/bash \
  TERM="${TERM:-xterm-256color}" LANG="${LANG:-C.UTF-8}" \
  DISPLAY="$DISPLAY" WAYLAND_DISPLAY="$WAYLAND_DISPLAY" XAUTHORITY="$XAUTHORITY" \
  XDG_RUNTIME_DIR="$XDG_RUNTIME_DIR" XDG_SESSION_TYPE="$XDG_SESSION_TYPE" \
  DBUS_SESSION_BUS_ADDRESS="$DBUS_SESSION_BUS_ADDRESS" \
  PATH=/usr/local/bin:/usr/bin:/bin \
  bash --rcfile "$RCFILE" -i
