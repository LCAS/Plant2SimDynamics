# Requirements for the VX300S plant scene

These commands target **Ubuntu 22.04 on x86-64** with ROS 2 Humble and Gazebo
Classic 11. Run project commands from the Plant2SimDynamics repository root.
An existing installation can skip the corresponding install step. The robot
scene creation and launch commands are in [README.md](README.md#vx300s-robot-scene-with-a-strawberry-plant).

## Ubuntu tools and Gazebo Classic

Install the tools used by the plant generator, Classic collision plugin, and
ROS workspace. Ubuntu 22.04 provides Gazebo Classic as the `gazebo` package.

```bash
sudo apt update
sudo apt install -y software-properties-common
sudo add-apt-repository -y universe
sudo apt update
sudo apt install -y curl git cmake build-essential python3-numpy \
  python3-venv libglu1-mesa gazebo libgazebo-dev
```

Build the plant collision plugin before generating a plant with
`--self-collision-delay`:

```bash
cmake -S str_dyn_gen/delayed_self_collision \
  -B str_dyn_gen/delayed_self_collision/build
cmake --build str_dyn_gen/delayed_self_collision/build
```

## ROS 2 Humble, MoveIt, and Interbotix

On a fresh machine, use [Trossen's ROS 2 installer](https://docs.trossenrobotics.com/interbotix_xsarms_docs/ros_interface/ros2/software_setup.html).
The `-p` argument places the workspace where `run_vx300s_plant.sh` expects it.
The installer prompts for optional Perception and MATLAB packages; they are
not needed for this simulation.

```bash
curl --fail --location --silent --show-error \
  https://raw.githubusercontent.com/Interbotix/interbotix_ros_manipulators/main/interbotix_ros_xsarms/install/amd64/xsarm_amd64_install.sh \
  --output /tmp/xsarm_amd64_install.sh
bash /tmp/xsarm_amd64_install.sh -d humble \
  -p "$PWD/robot_control/interbotix_ws"
```

Install the ROS packages used by the Gazebo controllers and MoveIt scene, then
source the local overlay:

```bash
sudo apt install -y ros-humble-moveit ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-ros2-control ros-humble-ros2-controllers
source /opt/ros/humble/setup.bash
./robot_control/build_interbotix_overlay.sh
source "$HOME/.cache/plant2sim/interbotix_ws/install/setup.bash"
ros2 pkg prefix interbotix_xsarm_moveit
```

After changing the Interbotix description or CAD finger meshes, rebuild the
local overlay as shown in [VX300S.md](robot_control/VX300S.md#local-setup).

## CAD finger export (only when the STEP file changes)

`robot_control/update_vx300s_fingers.py` needs the Python `gmsh` module. Keep
it in a separate virtual environment; the script uses the STEP file's solids
and surface compound to export the two moving finger assemblies.

```bash
python3 -m venv "$HOME/.venvs/plant2sim-cad"
"$HOME/.venvs/plant2sim-cad/bin/python" -m pip install 'gmsh==4.15.2'
"$HOME/.venvs/plant2sim-cad/bin/python" \
  robot_control/update_vx300s_fingers.py \
  '/path/to/8 - VXA-300-M_2-NEW.stp'
```

Rebuild `interbotix_xsarm_descriptions` using the command in
[VX300S.md](robot_control/VX300S.md#updated-cad-fingers) and restart the robot
launch to load the new meshes.
