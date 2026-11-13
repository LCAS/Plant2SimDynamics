#!/usr/bin/env bash
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: ./run_simulation.sh --file PATH [--sim auto|classic|gz]

Examples:
  ./run_simulation.sh --file str_dyn_gen/models_out/plant_test/plant_test_gz.world
  ./run_simulation.sh -f str_dyn_gen/models_out/plant_test/plant_test_ign.sdf --sim gz
EOF
}

world_file=""
simulator="auto"
while (($#)); do
  case "$1" in
    -f|--file)
      (($# >= 2)) || { echo "Missing path after $1" >&2; usage >&2; exit 2; }
      world_file="$2"; shift 2 ;;
    --sim)
      (($# >= 2)) || { echo "Missing simulator after --sim" >&2; usage >&2; exit 2; }
      simulator="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

[[ -n "$world_file" ]] || { echo "Specify a world file with --file PATH" >&2; usage >&2; exit 2; }
[[ -f "$world_file" ]] || { echo "File not found: $world_file" >&2; exit 1; }
world_file="$(realpath "$world_file")"

if [[ "$simulator" == auto ]]; then
  case "$world_file" in
    *.world) simulator=classic ;;
    *.sdf) simulator=gz ;;
    *) echo "Cannot infer simulator from extension; pass --sim classic or --sim gz" >&2; exit 2 ;;
  esac
fi

# Find the model search path containing model.config, for model:// references.
search_dir="$(dirname "$world_file")"
while [[ "$search_dir" != / && ! -f "$search_dir/model.config" ]]; do
  search_dir="$(dirname "$search_dir")"
done
if [[ -f "$search_dir/model.config" ]]; then
  resource_path="$(dirname "$search_dir")"
else
  resource_path="$(dirname "$world_file")"
fi

case "$simulator" in
  classic)
    command -v gazebo >/dev/null || { echo "Gazebo Classic (gazebo) is not installed" >&2; exit 127; }
    export GAZEBO_MODEL_PATH="$resource_path${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
    plugin_dir="$(dirname "$(realpath "$0")")/str_dyn_gen/delayed_self_collision/build"
    if [[ -f "$plugin_dir/libdelayed_plant_self_collision.so" ]]; then
      export GAZEBO_PLUGIN_PATH="$plugin_dir${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
    fi
    # Give each launch its own Gazebo master so it can run beside other
    # Classic instances without colliding on the default port 11345.
    master_port="$(python3 -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1", 0)); print(s.getsockname()[1]); s.close()')"
    export GAZEBO_MASTER_URI="http://127.0.0.1:$master_port"
    echo "Starting Gazebo Classic with master $GAZEBO_MASTER_URI"
    exec gazebo "$world_file" ;;
  gz)
    command -v gz >/dev/null || { echo "Gazebo Sim (gz) is not installed" >&2; exit 127; }
    export GZ_SIM_RESOURCE_PATH="$resource_path${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
    exec gz sim "$world_file" ;;
  *) echo "Unknown simulator '$simulator'; use auto, classic, or gz" >&2; exit 2 ;;
esac
