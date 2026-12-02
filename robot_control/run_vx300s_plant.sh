#!/usr/bin/env bash
set -e

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ros_setup="/opt/ros/humble/setup.bash"
native_ws="${PLANT2SIM_INTERBOTIX_WS:-${XDG_CACHE_HOME:-$HOME/.cache}/plant2sim/interbotix_ws}"
native_install="$native_ws/install"
project_install="$script_dir/interbotix_ws/install"
sdk_lib="$script_dir/interbotix_ws/debs/extracted/opt/ros/humble/lib"

if [[ ! -f "$ros_setup" ]]; then
  echo "ROS 2 Humble is required at $ros_setup" >&2
  exit 1
fi
source "$ros_setup"

overlay_valid() {
  local install_dir="$1"
  local setup_file
  [[ -f "$install_dir/setup.bash" ]] || return 1
  # On NTFS these files can be unsupported Windows reparse links. Checking
  # each package prevents sourcing a superficially present but broken setup.
  for setup_file in "$install_dir"/*/share/*/local_setup.bash; do
    [[ -f "$setup_file" ]] || return 1
  done
}

if overlay_valid "$native_install"; then
  overlay_setup="$native_install/setup.bash"
elif overlay_valid "$project_install"; then
  overlay_setup="$project_install/setup.bash"
else
  echo "Interbotix install has broken or missing package setup files; rebuilding locally." >&2
  "$script_dir/build_interbotix_overlay.sh"
  if ! overlay_valid "$native_install"; then
    echo "Interbotix rebuild did not produce a usable overlay at $native_install" >&2
    exit 1
  fi
  overlay_setup="$native_install/setup.bash"
fi

source "$overlay_setup"
if [[ -d "$sdk_lib" ]]; then
  export LD_LIBRARY_PATH="$sdk_lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
exec python3 "$script_dir/vx300s_plant.py" "$@"
