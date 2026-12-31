# Isolated local simulation only: own ROS domain, loopback, own Gazebo port, caches inside this project. Different from Phase 1 (84 / 11484), Phase 2 (85 / 11485), Phase 3 (86 / 11486), Phase 4 (87 / 11487) Phase 5 (88 / 11488) Phase 6 (89 / 11489) Phase 6.1 (90 / 11490) and Phase 7 (91 / 11491).
FLEET="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"; export FLEET
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH RMW_IMPLEMENTATION GAZEBO_MODEL_PATH GAZEBO_PLUGIN_PATH GAZEBO_RESOURCE_PATH
export XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}" PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
export HOME="$FLEET/.simhome" ROS_LOG_DIR="$FLEET/logs/ros"; mkdir -p "$HOME" "$ROS_LOG_DIR"
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
export ROS_DOMAIN_ID=92 ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://127.0.0.1:11492 GAZEBO_IP=127.0.0.1 GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_MODEL_PATH="$FLEET/world/models:$FLEET/models:$GAZEBO_MODEL_PATH"
command -v nvidia-smi >/dev/null && export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
sim_running() { pgrep -u "$(id -u)" -x 'gzserver|gzclient|gazebo' >/dev/null; }
