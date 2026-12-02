#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ros_setup="/opt/ros/humble/setup.bash"
native_ws="${PLANT2SIM_INTERBOTIX_WS:-${XDG_CACHE_HOME:-$HOME/.cache}/plant2sim/interbotix_ws}"
sdk_prefix="$script_dir/interbotix_ws/debs/extracted/opt/ros/humble"

if [[ ! -f "$ros_setup" ]]; then
  echo "ROS 2 Humble is required at $ros_setup" >&2
  exit 1
fi
if [[ ! -d "$script_dir/interbotix_ws/src" ]]; then
  echo "Interbotix sources are missing from $script_dir/interbotix_ws/src" >&2
  exit 1
fi

source "$ros_setup"
if [[ -d "$sdk_prefix" ]]; then
  export CMAKE_PREFIX_PATH="$sdk_prefix${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
  export LD_LIBRARY_PATH="$sdk_prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi

echo "Building Interbotix overlay on the Linux filesystem: $native_ws"
colcon --log-base "$native_ws/log" build \
  --base-paths "$script_dir/interbotix_ws/src" \
  --build-base "$native_ws/build" \
  --install-base "$native_ws/install" \
  --packages-up-to interbotix_xsarm_moveit \
  --executor sequential \
  --cmake-args -DBUILD_TESTING=OFF

echo "Interbotix overlay ready: $native_ws/install/setup.bash"
