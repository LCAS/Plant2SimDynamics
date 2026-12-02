# Plant2SimDynamics

For a plant, create simulation model considering physical dynamics, part of the Agri-OpenCore (AOC) project.

![example plants](assets/example_3_1.gif)



> [!IMPORTANT]
> This work is not yet finished and is still under development.
> The following instructions are for quick testing of the model.

### Requirements

See [REQUIREMENTS.md](REQUIREMENTS.md) for setup commands for the
VX300S plant scene.

To use the dynamic strawberry plant generation script y and the SDF/WORLD files, the following systems must be installed on Ubuntu 22.04:
- ROS2 humble 0.10.0-1jammy
- Gazebo Classic, version 11.10.2
- Gazebo Sim, version 6.17.0
- Visual Studio Code

## Random Dynamic Strawberry Plant generation

The str_dyn_gen_beta_3.2.0.py file generates an SDF model (a file type specific to the Gazebo environment) of an active strawberry plant with configurable dynamic and morphological properties. Plants are randomly generated based on an initial configuration that can be validated using a dataset and physical validation tests. To run the file correctly open the file in an environment like Visual Studio Code, you need to enter the path of your workspace in the WS_PATH variable.

```python
ws_path = '[your_workspace]/str_dyn_gen/'
```
It is recommended to change the name that the model will have to be able to identify it correctly, if not, the models will be rewritten with the assigned name. The variables in the following code block are the only ones that are recommended to modify to observe changes in the model configuration.

```python
case_name = 'model_name'

branch_min_n = 25        # Minimum number of branches in the plant
branch_max_n = 30        # Maximun number of branches in the plant
links_min_n = 2          # Minimum number of links per branch
links_max_n = 6          # Maximun number of links per branch
inflorescence_min_n = 5  # Minimum number of reproductive branches (flowers-fruits)
inflorescence_max_n = 8  # Maximun number of reproductive branches (flowers-fruits)
inflorescence_min_links = 4  # Minimum stem links before an inflorescence branches
```

Do not modify the code after that block. When executing the code, four files will be generated inside a folder with the name assigned in case_name: 

- **/model name/**
  - `model.sdf` (plant model)
  - `model.config` (model configuration file) 
  - `model_name_gz.world` (test world for Gazebo classic) 
  - `model_name_ign.sdf` (test world in Gazebo Ignition)



## World startup in Gazebo Classic/Ignition

To run the world in Gazebo, you must export the model path and the WORLD file path at a terminal of your computer. Running the Python code will print four lines that you can directly copy and paste another local terminal of the computer, the first two lines are for Gazebo Classic and the last two are for Gazebo Ignition. For Gazebo Classic the commands are as follows (change the necessary parts): 

```
export GAZEBO_MODEL_PATH=[your_workspace]/str_dyn_gen_3.0.1/models_out:$GAZEBO_MODEL_PATH
gazebo [your_workspace]/str_dyn_gen_3.0.1/models_out/model_name/model_name_gz.world
```

For Gazebo Ignition the commands are as follows (change the necessary parts):

```
export IGN_GAZEBO_RESOURCE_PATH="[your_workspace]/str_dyn_gen_3.0.1/models_out${IGN_GAZEBO_RESOURCE_PATH:+:$IGN_GAZEBO_RESOURCE_PATH}"
ign gazebo [your_workspace]/str_dyn_gen_3.0.1/models_out/model_name/model_name_ign.sdf
```

## VX300S robot scene with a strawberry plant

The `vx300s` launcher starts Gazebo Classic, MoveIt, and RViz together. It
creates a temporary world from a generated plant world, places the plant near
the robot, and spawns the robot through the Interbotix ROS 2 Humble launch.
Run these commands from the repository root. The local Interbotix sources and
dependencies must first be installed using the commands in
[REQUIREMENTS.md](REQUIREMENTS.md); see
[`robot_control/VX300S.md`](robot_control/VX300S.md) for setup details. Build
that overlay once. The helper builds on the Linux filesystem because symlink
installs on the NTFS project drive can become unreadable after remounting:

```bash
./robot_control/build_interbotix_overlay.sh
```

Generate the default plant once, then launch it with the VX300S and CAD
gripper:

```bash
python3 str_dyn_gen/str_dyn_gen_beta_3.2.0.py \
  --name plant_seed42 --output-dir str_dyn_gen/models_out --seed 42 \
  --strawberry-source legacy
./robot_control/run_vx300s_plant.sh
```

The launcher creates its combined world in a temporary directory and
removes it when stopped. Pass `--prepare-only` to validate the default
world without launching ROS, or `--plant-world PATH` to select another
generated Classic world. Stop the launch with Ctrl+C before starting
another instance.


<img src="assets/world_sim.png" alt="example sim" width="690" />



## Placing the model in an already created world (only for Gazebo Classic)

If you want to place the plant model in a previously created world file, this can be done using the Gazebo Classic GUI. To do this, add the path of the models_out folder in the Gazebo Insert section, then select the model and place it manually in the world.

<img src="assets/add_model.png" alt="example model" width="690" />

> [!WARNING]
> The model may present instability because the assigned configuration still lacks validity and the dynamic parameters have not been measured.
> Performance problems are due to auto collisions and the force of gravity.
> In Gazebo Ignition, auto collisions are disabled by default.


# Strawberry harvest plugin (only for Gazebo Classic)
In the harvest_str_models folder, you will find pre-created models that include the detach_plugin model plugin, which simulates plant harvesting by detaching parts of the reproductive branch under different types of stress.

Each folder includes the SDF model, the .config file, the model's own resources (textures and meshes), and the model's own harvest plugin. This model can be added to a Gazebo Classic world file via URI or by directly pasting the code. To test the plugin, you first need to modify the detach_plugin.cpp file located in the src folder. Adjust the following values ​​if you want to adjust the normal stress limit (tension at the base of the fruit) or the shear stress limit (compression along the stem). You can also adjust the reading time if desired.


```python
double normalStressThreshold = 1.5;
double shearStressThreshold = 0.7;
double readInterval = 0.01;
```
Once you have saved the changes to the cpp file, you need to copy the plugin. To do this, navigate to the model folder and run the following from the terminal:
```
cd detach_plugin
mkdir build
cd build
cmake ..
make
```
If there were no errors, from that same address in the terminal execute the following line:
```
export GAZEBO_PLUGIN_PATH=$GAZEBO_PLUGIN_PATH:$(pwd)
```
Next, run the .world file where you added the ag06_7_0 model from the same terminal. You can also run the gazebo command and add the model directly through the Gazebo GUI. If you ran it correctly from the terminal, you should see the force values ​​on the joint. To simulate harvesting, try applying a force to the fruit link or one of the branches strong enough to cause it to detach. This can be done to calibrate the force with the value entered in the code.

![harvest plant](assets/harvest_plant.gif)

The models folder will continue to be updated.

- **/ag06_7_0/**(only one branch shows dynamics)


## Background article

For background on the plant morphology, dynamic model, fracture plug-in, and validation approach, see [Physically Realistic Digital Replica of Strawberry Plants for Robotic Harvesting](docs/physically-realistic-digital-replica-strawberry-plants.md).

## WSL texture rendering diagnostics

Recorded WSLg, OpenGL environment, and texture-rendering diagnostic steps: [WSL texture rendering diagnostics](docs/wsl_texture_rendering_diagnostics.txt).


## Blender-generated strawberries

Generate a textured batch, then build a whole plant:

```bash
python3 generate_blender_strawberries.py --count 15 --seed 42
python3 str_dyn_gen/str_dyn_gen_beta_3.2.0.py --name blender_plant --seed 42 --strawberry-source blender
./run_simulation.sh --file str_dyn_gen/models_out/blender_plant/blender_plant_ign.sdf
```

Generation requires Blender 4.3 (use `--blender /path/to/blender`) and the
`synt_strawberry_picker` sibling repository with its procedural `.blend` asset.
Override those locations with `--generator` and `--blend`. The wrapper randomizes
shape, seed placement, scale, and ripeness, disables built-in leaves, caps each
berry at 15,000 triangles, and bakes a 2048-pixel diffuse PNG. Use `--max-faces`,
`--texture-resolution`, and `--yellow-range MIN MAX` to adjust these settings.
Existing batches require `--overwrite` to replace.

The plant generator defaults to `--strawberry-source auto`: it uses the batch at
`str_bl_gen/meshes/strawberry_plant/meshes/strawberries` when its manifest exists,
and otherwise uses the original DAE fruit. `--strawberry-source legacy` explicitly
selects the original assets. `--strawberry-dir PATH` selects a different baked
batch; `blender` mode fails clearly if it is missing or invalid.

Generated variants replace ripe fruit. Green fruit retains its original mesh
unless `--green-strawberry-dir PATH` supplies a separately generated green batch.
Ripeness is controlled by the supplied batch, not inferred from filenames.
The existing plant calyx is retained. OBJ bodies are fitted uniformly to the
plant's fruit size, placed with their top at the stem endpoint, and used for
matching visual/collision geometry. Their inertia uses an ellipsoid approximation.
OBJ, MTL, and diffuse textures are copied into each output model; Blender is
not needed to build plants from an existing batch or to run them in Gazebo.
Only manifest-listed bodies are sampled, so stale files are ignored.

`--seed` makes plant morphology and fruit selection repeatable. `--output-dir`
changes the parent directory for model folders. The generator writes `model.sdf`,
`model.config`, and both Classic and Ignition test worlds as before.

### Shared meshes with ripeness-specific textures

`str_dyn_gen/berry_ripeness_library.py` provides `generate_berry_variant()` for
reusing a geometry seed with multiple ripeness textures. Each export runs through
the original `generate_blender_strawberries.py` wrapper, including its origin
adjustment. Generate a range with:

```bash
python3 generate_ripeness_library.py --output-dir str_bl_gen/ripeness_library \
  --seeds 10 --ripeness-range 40 100 10 --seed 42
```

The library stores one OBJ and its original material template per seed, plus
one PNG per ripeness value:

```
berry_library/
  meshes/seed1.obj
  meshes/seed1.mtl
  ripeness40textures/seed1.png
  ripeness60textures/seed1.png
  ripeness80textures/seed1.png
```

The plant generator imports the library with `--ripeness-library-dir`, retaining
the original mesh and material definitions while assigning the selected PNG:

```bash
python3 str_dyn_gen/str_dyn_gen_beta_3.2.0.py --name ripeness_plant --seed 42 \
  --ripeness-library-dir str_bl_gen/ripeness_library
```

Each reproductive branch gets its own ripeness interval. By default, the plant
uses overall bounds 40–70 in steps of 2 and assigns each branch a window 6
units wide (for example, 48–54). Every ripe berry on that branch is selected
from its assigned interval. Override the overall bounds with
`--branch-ripeness-range MIN MAX`, the step with `--branch-ripeness-step N`, or
the window width with `--branch-ripeness-window N`. `--branch-ripeness 55`
assigns the one-value interval 55–55 to every branch. The generated model
records each branch's interval in `branch_ripeness_ranges.json`.

### Let branches settle before self-collision

For Gazebo Classic on Ubuntu 22.04, install the build dependencies and build
the collision-delay plugin once:

```bash
sudo apt update
sudo apt install g++ libgazebo-dev
cmake -S str_dyn_gen/delayed_self_collision -B str_dyn_gen/delayed_self_collision/build
cmake --build str_dyn_gen/delayed_self_collision/build
```

Generate a plant with `--self-collision-delay 3` to suppress contacts among
plant links for the first three seconds of simulation. Contacts with the plant's
`link_0` box stay enabled, and the original collision masks are restored after
the delay. Start the Classic world with `./run_simulation.sh --file
str_dyn_gen/models_out/PLANT/PLANT_gz.world` so Gazebo finds the plugin. The
timer advances in simulation time, so starting paused also pauses the timer.
Branches that overlap when contacts return may receive a sudden contact force.

When a selected texture is missing, the generator uses the shape seed saved
alongside a shared OBJ to bake that PNG through the original berry wrapper.
It then imports the new texture without replacing the shared mesh. The range
generator is also available directly as `str_dyn_gen/branch_ripeness_ranges.py`;
the plant's lookup logic lives in `str_dyn_gen/branch_berry_selection.py`.

Run integration checks with `python3 -m unittest discover -s tests -v`.
