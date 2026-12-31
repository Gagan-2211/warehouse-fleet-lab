# Isolated local simulation only: own ROS domain, loopback, own Gazebo port, caches kept inside this project.
FLEET_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"; export FLEET_ROOT
export XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}" PYTHONDONTWRITEBYTECODE=1
export HOME="$FLEET_ROOT/.simhome" ROS_LOG_DIR="$FLEET_ROOT/logs/ros"; mkdir -p "$HOME" "$ROS_LOG_DIR"
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
export ROS_DOMAIN_ID=84 ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://127.0.0.1:11484 GAZEBO_IP=127.0.0.1 GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_MODEL_PATH="$FLEET_ROOT/models:$GAZEBO_MODEL_PATH"
command -v nvidia-smi >/dev/null && export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
sim_running() { pgrep -u "$(id -u)" -x 'gzserver|gzclient|gazebo' >/dev/null; }
