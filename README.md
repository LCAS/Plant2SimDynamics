# Plant2SimDynamics

For a plant, create simulation model considering physical dynamics, part of the Agri-OpenCore (AOC) project.

![example plants](assets/example_3_1.gif)



> [!IMPORTANT]
> This work is not yet finished and is still under development.
> The following instructions are for quick testing of the model.

### Requirements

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


<img src="assets/world_sim.png" alt="example sim" width="690" />



## Placing the model in an already created world (only for Gazebo Classic)

If you want to place the plant model in a previously created world file, this can be done using the Gazebo Classic GUI. To do this, add the path of the models_out folder in the Gazebo Insert section, then select the model and place it manually in the world.

<img src="assets/add_model.png" alt="example model" width="690" />

> [!WARNING]
> The model may present instability because the assigned configuration still lacks validity and the dynamic parameters have not been measured.
> Performance problems are due to auto collisions and the force of gravity.
> In Gazebo Ignition, auto collisions are disabled by default.



