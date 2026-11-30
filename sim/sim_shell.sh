#!/usr/bin/env bash
# Opens a clean shell for the Gazebo simulation, independent of ~/.bashrc.
#
#   bash ~/Junaidali/Master_thesis/sim/sim_shell.sh
#
# Use it for EVERY terminal of the simulation (sim, navigation, navbim_goto.py,
# ros2 commands). Why: ~/.bashrc sources navbim_ws/install/setup.bash, which
# also loads nupoor_ws, saurabh_ws, turtlebot3_ws and vrx_ws (navbim_ws was
# built in a shell that had them). Then the simulation uses nupoor_ws's older
# Clearpath packages: the robot is spawned without its odometry TF publisher,
# odom -> base_link and map -> odom never appear, and navbim_goto.py fails with
# '"base_link" passed to lookupTransform ... does not exist'.
# Also ~/.bashrc sets ROS_DOMAIN_ID=6 and Fast DDS; the simulation uses 42 and
# Cyclone DDS (see navbim_setup_log.md F, "Gazebo + navbim: how to start").

RCFILE=$(mktemp /tmp/sim_shell_rc.XXXXXX)
cat > "$RCFILE" <<'EOF'
source /opt/ros/jazzy/setup.bash
source ~/Junaidali/navbim_ws/install/local_setup.bash   # local_setup: navbim only
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$HOME/Junaidali/Master_thesis/sim/config/cyclonedds.xml
cd ~/Junaidali/Master_thesis
PS1='(sim) \u@\h:\w\$ '
echo "sim shell: ROS Jazzy + navbim, domain $ROS_DOMAIN_ID, $RMW_IMPLEMENTATION"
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
