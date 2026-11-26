#!/usr/bin/env bash
set -e

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ros_setup="/opt/ros/humble/setup.bash"
overlay_setup="$script_dir/interbotix_ws/install/setup.bash"
sdk_lib="$script_dir/interbotix_ws/debs/extracted/opt/ros/humble/lib"

if [[ ! -f "$ros_setup" ]]; then
  echo "ROS 2 Humble is required at $ros_setup" >&2
  exit 1
fi
if [[ ! -f "$overlay_setup" ]]; then
  echo "Build the Interbotix overlay first; see robot_control/VX300S.md" >&2
  exit 1
fi

source "$ros_setup"
source "$overlay_setup"
if [[ -d "$sdk_lib" ]]; then
  export LD_LIBRARY_PATH="$sdk_lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
exec python3 "$script_dir/vx300s_plant.py" "$@"
