import xml.etree.cElementTree as ET
from xml.dom import minidom
import numpy as np
import random
import os
import argparse
import json
from pathlib import Path
from blender_assets import load_berries
from branch_ripeness_ranges import generate_branch_ranges
from branch_berry_selection import RipenessBerrySelector


'''
GENERATION OF DYNAMICALLY ACTIVE STRAWBERRY PLANTS (in development)

By: Luis Herrera Ubaldo 
University of Lincoln
Universidad Autonoma Chapingo
'''


# IMPORTANT 
################################################################################################
# Enter the path to your workspace.
ws_path = os.path.dirname(os.path.abspath(__file__)) + os.sep
# Change the model name. If you don't, the file will be overwritten.
case_name = 'plant_test'
parser = argparse.ArgumentParser(description='Generate a dynamic strawberry plant and Gazebo worlds.')
parser.add_argument('--name', default=case_name, help='output model name')
parser.add_argument('--output-dir', type=Path, default=Path(ws_path) / 'models_out',
                    help='directory containing generated model folders')
parser.add_argument('--seed', type=int, help='repeatable plant and fruit selection')
parser.add_argument('--strawberry-source', choices=('auto', 'legacy', 'blender'), default='auto',
                    help='auto uses the Blender batch when its manifest exists')
parser.add_argument('--strawberry-dir', type=Path,
                    default=Path(ws_path).parent / 'str_bl_gen/meshes/strawberry_plant/meshes/strawberries',
                    help='textured Blender batch for ripe fruit')
parser.add_argument('--green-strawberry-dir', type=Path,
                    help='optional separate Blender batch for green fruit')
parser.add_argument('--ripeness-library-dir', type=Path,
                    help='optimized shared-mesh library with ripeness-specific texture folders')
parser.add_argument('--branch-ripeness', type=float,
                    help='exact ripeness for each reproductive branch; bake missing textures on demand')
parser.add_argument('--branch-ripeness-range', type=int, nargs=2, metavar=('MIN', 'MAX'),
                    help='overall ripeness bounds for generated branch ranges (default: 40 70)')
parser.add_argument('--branch-ripeness-step', type=int, default=2,
                    help='ripeness increment within each branch range (default: 2)')
parser.add_argument('--branch-ripeness-window', type=int, default=6,
                    help='width of each branch range (default: 6)')
parser.add_argument('--self-collision-delay', type=float, default=0,
                    help='Gazebo Classic: delay collisions among plant links for N simulation seconds')
args = parser.parse_args()
if args.self_collision_delay < 0:
    parser.error('--self-collision-delay must be nonnegative')
if args.self_collision_delay > 0 and not (Path(ws_path) / 'delayed_self_collision/build/libdelayed_plant_self_collision.so').is_file():
    parser.error('missing collision-delay plugin; install g++ and libgazebo-dev, then run '
                 'cmake -S str_dyn_gen/delayed_self_collision -B str_dyn_gen/delayed_self_collision/build '
                 'and cmake --build str_dyn_gen/delayed_self_collision/build')
if not args.name or Path(args.name).name != args.name or args.name in ('.', '..'):
    parser.error('--name must be a single directory name')
if args.strawberry_source == 'legacy' and args.green_strawberry_dir:
    parser.error('--green-strawberry-dir cannot be used with legacy mode')
if (args.branch_ripeness is not None or args.branch_ripeness_range) and not args.ripeness_library_dir:
    parser.error('branch ripeness options require --ripeness-library-dir')
if args.branch_ripeness is not None and args.branch_ripeness_range:
    parser.error('choose --branch-ripeness or --branch-ripeness-range')
if args.branch_ripeness_range and args.branch_ripeness_range[0] > args.branch_ripeness_range[1]:
    parser.error('branch ripeness range minimum must not exceed maximum')
if args.branch_ripeness_step < 1 or args.branch_ripeness_window < 0 or args.branch_ripeness_window % args.branch_ripeness_step:
    parser.error('branch ripeness step must be positive and window must be a nonnegative multiple of step')
case_name = args.name
if args.seed is not None:
    random.seed(args.seed)
    np.random.seed(args.seed)
berry_rng = random.Random(args.seed)

################################################################################################



# ESSENTIAL MORPHOLOGICAL PARAMETERS
# The following parameters can be modified to observe differences in the model.
branch_min_n = 20           # Minimum number of branches in the plant
branch_max_n = 25           # Maximun number of branches in the plant
links_min_n = 2             # Minimum number of links per branch
links_max_n = 6             # Maximun number of links per branch
inflorescence_min_n = 5     # Minimum number of reproductive branches (flowers-fruits)
inflorescence_max_n = 8     # Maximun number of reproductive branches (flowers-fruits)
ripe_fruit_branch_min_n = 3  # Minimum reproductive branches ending in ripe fruit
inflorescence_min_links = 4  # Minimum stem links before an inflorescence branches



# PLANT STRUCTURES PARAMETERS
# The following values ​​are still under development, do not modify.
leaf_min_pitch = 1.2
leaf_max_pitch = 0.5
leaf_margin_yaw = 0.2
leaf_links_open = 4
crown_setpoint = [0.2, 0.2, 0.4, 0, 0, 0]
branch_length = 0.04
branch_mass = 0.0001
branch_collision_diameter, branch_visual_diameter = 0.003, 0.003
branch_stifness,branch_damping = 0.01, 0.00005
branch_inertial_i_xx_yy, branch_inertial_izz = 2.2e-07, 1e-08
leaf_min_mass, leaf_max_mass = 0.0001, 0.0002
leaf_stifness, leaf_damping = 0.01, 0.00005
leaf_max_scale_visual, leaf_max_scale_collision = 1.3, 0.4
flower_min_mass, flower_max_mass = 0.0001, 0.0002
flower_stifness, flower_damping = 0.01, 0.00005
flower_max_scale_visual, flower_max_scale_collision = 0.5, 0.3
green_min_mass, green_max_mass = 0.0006, 0.0008
green_stifness, green_damping = 0.01, 0.00005
green_max_scale_visual, green_max_scale_collision = 0.2, 0.2
fruit_min_mass, fruit_max_mass = 0.001, 0.003
fruit_stifness, fruit_damping = 0.01, 0.00005
fruit_max_scale_visual, fruit_max_scale_collision = 0.4, 0.4



# SCRIPT: THE FOLLOWING CODE IS STILL UNDER DEVELOPMENT, DO NOT MODIFY
################################################################################################

decimals = 8
path_sdf = os.path.join(str(args.output_dir.resolve()), case_name)
os.makedirs(path_sdf, exist_ok=True)
blender_berries = []
green_blender_berries = []
ripeness_selector = None
try:
    if args.ripeness_library_dir:
        ripeness_selector = RipenessBerrySelector(args.ripeness_library_dir,
                                                   Path(path_sdf) / 'meshes/blender/ripeness', berry_rng)
        blender_berries = ripeness_selector.assets
    elif args.strawberry_source == 'blender' or (args.strawberry_source == 'auto' and
                                              (args.strawberry_dir / 'manifest.json').exists()):
        blender_berries = load_berries(args.strawberry_dir, Path(path_sdf) / 'meshes/blender/ripe')
    if args.green_strawberry_dir:
        green_blender_berries = load_berries(args.green_strawberry_dir, Path(path_sdf) / 'meshes/blender/green')
except (OSError, ValueError, KeyError, TypeError) as exc:
    parser.error(f'Cannot load Blender strawberries: {exc}')

for asset_pool in (blender_berries, green_blender_berries):
    berry_rng.shuffle(asset_pool)
berry_pool_positions = {id(blender_berries): 0, id(green_blender_berries): 0}

branch_visual   = os.path.join(ws_path, 'meshes', 'steams', 'steam_3_mesh.dae')
visual_mesh_2   = os.path.join(ws_path, 'meshes', 'steams', 'steam_0.003_0.02.dae')
visual_mesh_1   = os.path.join(ws_path, 'meshes', 'steams', 'steam_0.003_0.01.dae')
leaf_visual     = os.path.join(ws_path, 'meshes', 'strawberry_plant', 'meshes', 'leaves', 'g1', 'leaf5_g1.dae')
flower_visual   = os.path.join(ws_path, 'meshes', 'strawberry_plant', 'meshes','flowers', 'f1.dae')
green_visual    = os.path.join(ws_path, 'meshes', 'strawberry_plant', 'meshes','strawberries', 'g2', 'sb1_g2.dae')
fruit_visual    = os.path.join(ws_path, 'meshes', 'strawberry_plant', 'meshes','strawberries', 'r3', 'sb1_r3.dae')
calyx_mesh      = os.path.join(ws_path, 'meshes', 'strawberry_plant', 'meshes','calyx', 'sb1', 'calyx1_sb1.dae')

def set_link_0():
    # Link_0
    link_0 = ET.SubElement(model, 'link', name='link_0')
    inertial_0 = ET.SubElement(link_0, 'inertial')
    ET.SubElement(inertial_0, 'mass').text = '38.4'
    inertia_0 = ET.SubElement(inertial_0, 'inertia')
    ET.SubElement(inertia_0, 'ixx').text = '1.024'
    ET.SubElement(inertia_0, 'ixy').text = '0'
    ET.SubElement(inertia_0, 'ixz').text = '0'
    ET.SubElement(inertia_0, 'iyy').text = '1.024'
    ET.SubElement(inertia_0, 'iyz').text = '0'
    ET.SubElement(inertia_0, 'izz').text = '1.024'
    ET.SubElement(inertial_0, 'pose').text = '0 0 0 0 -0 0'
    ET.SubElement(link_0, 'pose').text = '0.2 0.2 0.2 0 -0 0'
    ET.SubElement(link_0, 'gravity').text = '1'
    ET.SubElement(link_0, 'self_collide').text = '1'
    ET.SubElement(link_0, 'kinematic').text = '0'
    ET.SubElement(link_0, 'enable_wind').text = '0'
    visual_0 = ET.SubElement(link_0, 'visual', name='visual')
    ET.SubElement(visual_0, 'pose').text = '0 0 0 0 -0 0'
    geometry_0 = ET.SubElement(visual_0, 'geometry')
    box_0 = ET.SubElement(geometry_0, 'box')
    ET.SubElement(box_0, 'size').text = '0.2 0.4 0.4'
    material_0 = ET.SubElement(visual_0, 'material')
    ET.SubElement(material_0, 'lighting').text = '1'
    script_0 = ET.SubElement(material_0, 'script')
    ET.SubElement(script_0, 'uri').text = 'file://media/materials/scripts/gazebo.material'
    ET.SubElement(script_0, 'name').text = 'Gazebo/White'
    shader_0 = ET.SubElement(material_0, 'shader', type='pixel')
    ET.SubElement(shader_0, 'normal_map').text = '__default__'
    ET.SubElement(material_0, 'ambient').text = '0.3 0.3 0.3 1'
    ET.SubElement(material_0, 'diffuse').text = '0.7 0.7 0.7 1'
    ET.SubElement(material_0, 'specular').text = '0.01 0.01 0.01 1'
    ET.SubElement(material_0, 'emissive').text = '0 0 0 1'
    ET.SubElement(visual_0, 'transparency').text = '0'
    ET.SubElement(visual_0, 'cast_shadows').text = '1'
    collision_0 = ET.SubElement(link_0, 'collision', name='collision')
    ET.SubElement(collision_0, 'laser_retro').text = '0'
    ET.SubElement(collision_0, 'max_contacts').text = '10'
    ET.SubElement(collision_0, 'pose').text = '0 0 0 0 -0 0'
    geometry_col_0 = ET.SubElement(collision_0, 'geometry')
    box_col_0 = ET.SubElement(geometry_col_0, 'box')
    ET.SubElement(box_col_0, 'size').text = '0.2 0.4 0.4'
    surface_0 = ET.SubElement(collision_0, 'surface')
    friction_0 = ET.SubElement(surface_0, 'friction')
    ode_0 = ET.SubElement(friction_0, 'ode')
    ET.SubElement(ode_0, 'mu').text = '1'
    ET.SubElement(ode_0, 'mu2').text = '1'
    ET.SubElement(ode_0, 'fdir1').text = '0 0 0'
    ET.SubElement(ode_0, 'slip1').text = '0'
    ET.SubElement(ode_0, 'slip2').text = '0'
    torsional_0 = ET.SubElement(friction_0, 'torsional')
    ET.SubElement(torsional_0, 'coefficient').text = '1'
    ET.SubElement(torsional_0, 'patch_radius').text = '0'
    ET.SubElement(torsional_0, 'surface_radius').text = '0'
    ET.SubElement(torsional_0, 'use_patch_radius').text = '1'
    ode_torsional_0 = ET.SubElement(torsional_0, 'ode')
    ET.SubElement(ode_torsional_0, 'slip').text = '0'
    bounce_0 = ET.SubElement(surface_0, 'bounce')
    ET.SubElement(bounce_0, 'restitution_coefficient').text = '0'
    ET.SubElement(bounce_0, 'threshold').text = '1e+06'
    contact_0 = ET.SubElement(surface_0, 'contact')
    ET.SubElement(contact_0, 'collide_without_contact').text = '0'
    ET.SubElement(contact_0, 'collide_without_contact_bitmask').text = '1'
    ET.SubElement(contact_0, 'collide_bitmask').text = '1'
    ode_contact_0 = ET.SubElement(contact_0, 'ode')
    ET.SubElement(ode_contact_0, 'soft_cfm').text = '0'
    ET.SubElement(ode_contact_0, 'soft_erp').text = '0.2'
    ET.SubElement(ode_contact_0, 'kp').text = '1e+13'
    ET.SubElement(ode_contact_0, 'kd').text = '1'
    ET.SubElement(ode_contact_0, 'max_vel').text = '0.01'
    ET.SubElement(ode_contact_0, 'min_depth').text = '0'
    bullet_0 = ET.SubElement(contact_0, 'bullet')
    ET.SubElement(bullet_0, 'split_impulse').text = '1'
    ET.SubElement(bullet_0, 'split_impulse_penetration_threshold').text = '-0.01'
    ET.SubElement(bullet_0, 'soft_cfm').text = '0'
    ET.SubElement(bullet_0, 'soft_erp').text = '0.2'
    ET.SubElement(bullet_0, 'kp').text = '1e+13'
    ET.SubElement(bullet_0, 'kd').text = '1'
    ET.SubElement(model, 'static').text = '0'
    ET.SubElement(model, 'allow_auto_disable').text = '1'

def poses_branch_matrix(links, setpoint, length, decimals):

    poses = []
    punto = (setpoint[0],setpoint[1],setpoint[2])
    for i in range(0,links):
        pose = []
        roll = 0
        pitch = setpoint[4]
        yaw = setpoint[5]
        centro = center_sphere(length/2, punto, roll, pitch + 1.570796, yaw)
        x, y, z = centro
        pose.append(round(x, decimals))
        pose.append(round(y, decimals))
        pose.append(round(z, decimals))
        pose.append(roll)
        pose.append(pitch)
        pose.append(yaw)
        punto = center_sphere(length/2, centro, roll, pitch + 1.570796, yaw)
        poses.append(pose)
    return poses

def xml_branch(poses_link, parent_name, length, visual_mesh, count, stifness, damping):


    for e in range(0,len(poses_link)):

        link_name = f"{parent_name}f{e+1}{count}"
        link_pose = f"{poses_link[e][0]} {poses_link[e][1]} {poses_link[e][2]} {poses_link[e][3]} {poses_link[e][4]} {poses_link[e][5]}"
        link_colide = '0' if e == 0 else '1'
        branch_collision_c = f"{branch_collision_diameter} {branch_collision_diameter} {length}"
        joint_pose_c = f"0 0 {-length/2} 0 -0 0"
        branch_mass_c = f"{branch_mass}"
        branch_stifness_c = f"{stifness}"
        branch_damping_c = f"{damping}"
        branch_inertial_ixx_c = f"{2.2e-07}"
        branch_inertial_iyy_c = f"{2.2e-07}"
        branch_inertial_izz_c = f"{1e-08}"

        link = ET.SubElement(model, 'link', name= link_name) #NAME
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'mass').text = branch_mass_c #MASS
        inertia = ET.SubElement(inertial, 'inertia')
        ET.SubElement(inertia, 'ixx').text = branch_inertial_ixx_c #INERTIAL X
        ET.SubElement(inertia, 'ixy').text = '0'
        ET.SubElement(inertia, 'ixz').text = '0'
        ET.SubElement(inertia, 'iyy').text = branch_inertial_iyy_c #INERTIAL Y
        ET.SubElement(inertia, 'iyz').text = '0'
        ET.SubElement(inertia, 'izz').text = branch_inertial_izz_c #INERTIAL Z
        ET.SubElement(inertial, 'pose').text = '0 0 0 0 -0 0'
        ET.SubElement(link, 'pose').text = link_pose #POSE
        ET.SubElement(link, 'gravity').text = '1'
        ET.SubElement(link, 'self_collide').text = link_colide #COLIDE
        ET.SubElement(link, 'kinematic').text = '0'
        ET.SubElement(link, 'enable_wind').text = '0'
        visual = ET.SubElement(link, 'visual', name='visual')
        ET.SubElement(visual, 'pose').text = '0 0 0 0 -0 0'
        geometry = ET.SubElement(visual, 'geometry')
        mesh = ET.SubElement(geometry, 'mesh')
        ET.SubElement(mesh, 'uri').text = visual_mesh #VISUAL MESH
        material = ET.SubElement(visual, 'material')
        ET.SubElement(material, 'lighting').text = '1'
        script = ET.SubElement(material, 'script')
        ET.SubElement(script, 'uri').text = 'file://media/materials/scripts/gazebo.material'
        ET.SubElement(script, 'name').text = 'Gazebo/Grey'
        shader = ET.SubElement(material, 'shader', type='pixel')
        ET.SubElement(shader, 'normal_map').text = '__default__'
        ET.SubElement(material, 'ambient').text =  '0.388 0.239 0.102 1' #'0.114 0.443 0.082 1' #'0.122 0.443 0.082 1'
        ET.SubElement(material, 'diffuse').text = '0.7 0.7 0.7 1'
        ET.SubElement(material, 'specular').text = '0.01 0.01 0.01 1'
        ET.SubElement(material, 'emissive').text = '0 0 0 1'
        ET.SubElement(visual, 'transparency').text = '0'
        ET.SubElement(visual, 'cast_shadows').text = '1'
        collision = ET.SubElement(link, 'collision', name='collision')
        ET.SubElement(collision, 'laser_retro').text = '0'
        ET.SubElement(collision, 'max_contacts').text = '10'
        ET.SubElement(collision, 'pose').text = '0 0 0 0 -0 0'
        geometry_col = ET.SubElement(collision, 'geometry')
        box = ET.SubElement(geometry_col, 'box')
        ET.SubElement(box, 'size').text = branch_collision_c #COLLISION
        surface = ET.SubElement(collision, 'surface')
        friction = ET.SubElement(surface, 'friction')
        ode_friction = ET.SubElement(friction, 'ode')
        ET.SubElement(ode_friction, 'mu').text = '1'
        ET.SubElement(ode_friction, 'mu2').text = '1'
        ET.SubElement(ode_friction, 'fdir1').text = '0 0 0'
        ET.SubElement(ode_friction, 'slip1').text = '0'
        ET.SubElement(ode_friction, 'slip2').text = '0'
        torsional = ET.SubElement(friction, 'torsional')
        ET.SubElement(torsional, 'coefficient').text = '1'
        ET.SubElement(torsional, 'patch_radius').text = '0'
        ET.SubElement(torsional, 'surface_radius').text = '0'
        ET.SubElement(torsional, 'use_patch_radius').text = '1'
        torsional_ode = ET.SubElement(torsional, 'ode')
        ET.SubElement(torsional_ode, 'slip').text = '0'
        bounce = ET.SubElement(surface, 'bounce')
        ET.SubElement(bounce, 'restitution_coefficient').text = '0'
        ET.SubElement(bounce, 'threshold').text = '1e+06'
        contact = ET.SubElement(surface, 'contact')
        ET.SubElement(contact, 'collide_without_contact').text = '0'
        ET.SubElement(contact, 'collide_without_contact_bitmask').text = '1'
        ET.SubElement(contact, 'collide_bitmask').text = '1'
        contact_ode = ET.SubElement(contact, 'ode')
        ET.SubElement(contact_ode, 'soft_cfm').text = '0'
        ET.SubElement(contact_ode, 'soft_erp').text = '0.2'
        ET.SubElement(contact_ode, 'kp').text = '1e+13'
        ET.SubElement(contact_ode, 'kd').text = '1'
        ET.SubElement(contact_ode, 'max_vel').text = '0.01'
        ET.SubElement(contact_ode, 'min_depth').text = '0'
        contact_bullet = ET.SubElement(contact, 'bullet')
        ET.SubElement(contact_bullet, 'split_impulse').text = '1'
        ET.SubElement(contact_bullet, 'split_impulse_penetration_threshold').text = '-0.01'
        ET.SubElement(contact_bullet, 'soft_cfm').text = '0'
        ET.SubElement(contact_bullet, 'soft_erp').text = '0.2'
        ET.SubElement(contact_bullet, 'kp').text = '1e+13'
        ET.SubElement(contact_bullet, 'kd').text = '1'


        joint_name = f"{link_name}_{e+1}"
        joint_parent = parent_name
        joint_child = link_name
        
        joint = ET.SubElement(model, 'joint', {'name': joint_name, 'type': 'universal'}) #NAME
        ET.SubElement(joint, 'parent').text = joint_parent #PARENT
        ET.SubElement(joint, 'child').text = joint_child #CHILD
        ET.SubElement(joint, 'pose').text = joint_pose_c #JOINT POSE
        axis = ET.SubElement(joint, 'axis')
        ET.SubElement(axis, 'xyz').text = '1 0 0'
        limit1 = ET.SubElement(axis, 'limit')
        ET.SubElement(limit1, 'lower').text = '-1.79769e+308'
        ET.SubElement(limit1, 'upper').text = '1.79769e+308'
        ET.SubElement(limit1, 'effort').text = '-1'
        ET.SubElement(limit1, 'velocity').text = '-1'
        dynamics1 = ET.SubElement(axis, 'dynamics')
        ET.SubElement(dynamics1, 'spring_reference').text = '0'
        ET.SubElement(dynamics1, 'spring_stiffness').text = branch_stifness_c #STIFFNESS AXIS 1
        ET.SubElement(dynamics1, 'damping').text = branch_damping_c #DAMPING AXIS 2
        ET.SubElement(dynamics1, 'friction').text = '0'
        axis2 = ET.SubElement(joint, 'axis2')
        ET.SubElement(axis2, 'xyz').text = '0 1 0'
        limit2 = ET.SubElement(axis2, 'limit')
        ET.SubElement(limit2, 'lower').text = '-1.79769e+308'
        ET.SubElement(limit2, 'upper').text = '1.79769e+308'
        ET.SubElement(limit2, 'effort').text = '-1'
        ET.SubElement(limit2, 'velocity').text = '-1'
        dynamics2 = ET.SubElement(axis2, 'dynamics')
        ET.SubElement(dynamics2, 'spring_reference').text = '0'
        ET.SubElement(dynamics2, 'spring_stiffness').text = branch_stifness_c #STIFFNESS AXIS 1
        ET.SubElement(dynamics2, 'damping').text = branch_damping_c #DAMPING AXIS 2
        ET.SubElement(dynamics2, 'friction').text = '0'
        physics = ET.SubElement(joint, 'physics')
        ode = ET.SubElement(physics, 'ode')
        ode_limit = ET.SubElement(ode, 'limit')
        ET.SubElement(ode_limit, 'cfm').text = '0'
        ET.SubElement(ode_limit, 'erp').text = '0.2'
        suspension = ET.SubElement(ode, 'suspension')
        ET.SubElement(suspension, 'cfm').text = '0'
        ET.SubElement(suspension, 'erp').text = '0.2'
        parent = link_name
    return parent

def distribution_random(n,decimals,min_val,max_val):
    if decimals == 0:
        return [random.randint(min_val, max_val) for _ in range(n)]
    else:
        return [round(random.uniform(min_val,max_val), decimals) for _ in range(n)]

def distribution_random_uniform(n,decimals,min_val,max_val):
    result = set()
    while len(result) < n:
        if decimals == 0:
            val = random.randint(min_val, max_val)
        else:
            val = round(random.uniform(min_val, max_val), decimals)
        result.add(val)
    return list(result)

def distribution_random_adjust(n, decimals, min_val, max_val, margin):
    
    generated = []

    original_margin = margin
    max_attempts = 10000

    while len(generated) < n:
        attempts = 0
        while attempts < max_attempts:
            if decimals == 0:
                num = random.randint(min_val, max_val)
            else:
                num = round(random.uniform(min_val, max_val), decimals)
            if all(abs(num - g) >= margin for g in generated):
                generated.append(num)
                break

            attempts += 1

        if attempts >= max_attempts:
            margin *= 0.9
            if margin <= 0:
                raise ValueError("EXTREME VALUE. Please reduce n value.")

    return generated

def distribution_random_adjust_2d(reference_list, decimals, min_val, max_val, margin):

    n = len(reference_list)
    generated = [None] * n

    max_attempts = 10000

    for i in range(n):
        attempts = 0
        while attempts < max_attempts:
            if decimals == 0:
                num = random.randint(min_val, max_val)
            else:
                num = round(random.uniform(min_val, max_val), decimals)

            is_valid = True
            for j in range(i):
                if reference_list and reference_list[i] == reference_list[j]:
                    if generated[j] is not None and abs(num - generated[j]) < margin:
                        is_valid = False
                        break

            if is_valid:
                generated[i] = num
                break

            attempts += 1

        if attempts >= max_attempts:
            margin *= 0.9
            if margin <= 0:
                raise ValueError(f"EXTREME VALUE. Please reduce n value.")

    return generated

def distribution_random_adjust_3d(reference_list, decimals, min_val, max_val, margin, margin2):

    n = len(reference_list)
    generated = [None] * n

    max_attempts = 10000

    for i in range(n):
        attempts = 0
        while attempts < max_attempts:
            if decimals == 0:
                num = random.randint(min_val, max_val)
            else:
                num = round(random.uniform(min_val, max_val), decimals)

            is_valid = True
            for j in range(i):
                if generated[j] is not None:
                    # Decidir qué margen usar
                    current_margin = margin if reference_list[i] == reference_list[j] else margin2
                    if abs(num - generated[j]) < current_margin:
                        is_valid = False
                        break

            if is_valid:
                generated[i] = num
                break

            attempts += 1

        if attempts >= max_attempts:
            margin *= 0.9
            margin2 *= 0.9
            if margin <= 0 or margin2 <= 0:
                raise ValueError(f"EXTREME VALUE. Please reduce n value or margins.")

    return generated

def distribution_random_proportional(reference_list,min_list,max_list,decimals,min_val,max_val,noise_level):
    escala = (max_val - min_val) / (max_list - min_list)

    def escalar(valor):
        return min_val + (valor - min_list) * escala

    rango_ruido = abs(max_val - min_val)

    def limitar(valor):
        low = min(min_val, max_val)
        high = max(min_val, max_val)
        return max(low, min(high, valor))

    lista_escalada = []

    for x in reference_list:
        valor_escalado = escalar(x)
        ruido = random.uniform(-noise_level, noise_level) * rango_ruido
        valor_con_ruido = valor_escalado + ruido
        valor_con_ruido = limitar(valor_con_ruido)

        if decimals == 0:
            valor_con_ruido = int(round(valor_con_ruido))
        else:
            valor_con_ruido = round(valor_con_ruido, decimals)

        lista_escalada.append(valor_con_ruido)

    return lista_escalada

def center_sphere(radio, punto, roll, pitch, yaw):

    x_p, y_p, z_p = punto

    R_x = np.array([[1, 0, 0],
                    [0, np.cos(roll), -np.sin(roll)],
                    [0, np.sin(roll), np.cos(roll)]])
    
    R_y = np.array([[np.cos(pitch), 0, np.sin(pitch)],
                    [0, 1, 0],
                    [-np.sin(pitch), 0, np.cos(pitch)]])
    
    R_z = np.array([[np.cos(yaw), -np.sin(yaw), 0],
                    [np.sin(yaw), np.cos(yaw), 0],
                    [0, 0, 1]])
    
    R = R_z @ R_y @ R_x
    r_vector = np.array([radio, 0, 0])
    r_rotado = R @ r_vector
    x_c = x_p - r_rotado[0]
    y_c = y_p - r_rotado[1]
    z_c = z_p - r_rotado[2]
    
    return x_c, y_c, z_c

sdf = ET.Element('sdf', version='1.7')
model = ET.SubElement(sdf, 'model', name= case_name)
set_link_0()

n_branch = distribution_random(1,0,branch_min_n,branch_max_n)
n_inflorescence = distribution_random(1,0,inflorescence_min_n,inflorescence_max_n)
n_leaf = n_branch[0] - n_inflorescence[0]
if ripe_fruit_branch_min_n < 0 or ripe_fruit_branch_min_n > n_inflorescence[0]:
    raise ValueError('ripe_fruit_branch_min_n must be between 0 and the generated number of reproductive branches')
if ripe_fruit_branch_min_n and links_max_n < 6:
    raise ValueError('links_max_n must be at least 6 to guarantee ripe-fruit branches')
n_links = distribution_random(n_branch[0],0,links_min_n,links_max_n)
if inflorescence_min_links < 1:
    raise ValueError('inflorescence_min_links must be at least 1')
if links_max_n < inflorescence_min_links + 1:
    raise ValueError('links_max_n must allow inflorescence_min_links after the reproductive-branch link is removed')
# Reproductive branches lose one link below; enforce the requested minimum
# on their final link count so inflorescences do not branch too close to source.
for index in range(n_leaf, n_branch[0]):
    n_links[index] = max(n_links[index], inflorescence_min_links + 1)
# Reproductive branches lose one link below, so set at least N of them to 6+
# beforehand; they will still have 5+ links and be classified as ripe fruit.
if ripe_fruit_branch_min_n:
    ripe_indices = random.sample(range(n_leaf, n_branch[0]), ripe_fruit_branch_min_n)
    for index in ripe_indices:
        n_links[index] = max(n_links[index], 6)
an_branch_pitch = distribution_random_proportional(n_links,links_min_n,links_max_n,decimals,leaf_min_pitch,leaf_max_pitch,0.2)
an_branch_yaw = distribution_random_adjust_2d(n_links,decimals,-np.pi,np.pi,leaf_margin_yaw)
an_branch_yaw = distribution_random_adjust_3d(n_links,decimals,-np.pi,np.pi,0.2,0.1)

for e in range(n_leaf, len(n_links)):
    n_links[e] = n_links[e] - 1

poses_link = []
names_terminals = []
for e in range(0, len(n_links)):
    poses = []
    punto = (crown_setpoint[0], crown_setpoint[1], crown_setpoint[2])
    for i in range(0,n_links[e]):
        pose = []
        roll = 0
        pitch = an_branch_pitch[e]
        yaw = an_branch_yaw[e]
        centro = center_sphere(branch_length/2, punto, roll, pitch, yaw)
        x, y, z = centro
        pose.append(round(x, decimals))
        pose.append(round(y, decimals))
        pose.append(round(z, decimals))
        pose.append(roll)
        pose.append(pitch - 1.570796 + crown_setpoint[4])
        pose.append(yaw + crown_setpoint[5])
        punto = center_sphere(branch_length/2, centro, roll, pitch, yaw)
        poses.append(pose)
    poses_link.append(poses)

for k in range(0,len(poses_link)):
    
    for e in range(0,len(poses_link[k])):

        link_name = f"{k+1}l{e+1}"
        name_terminal = link_name
        link_pose = f"{poses_link[k][e][0]} {poses_link[k][e][1]} {poses_link[k][e][2]} {poses_link[k][e][3]} {poses_link[k][e][4]} {poses_link[k][e][5]}"
        link_colide = '0' if e == 0 else '1'
        branch_collision_c = f"{branch_collision_diameter} {branch_collision_diameter} {branch_length}"
        branch_mass_c = f"{branch_mass}"
        branch_stifness_c = f"{branch_stifness}"
        branch_damping_c = f"{branch_damping}"
        branch_inertial_ixx_c = f"{branch_inertial_i_xx_yy}"
        branch_inertial_iyy_c = f"{branch_inertial_i_xx_yy}"
        branch_inertial_izz_c = f"{branch_inertial_izz}"

        link = ET.SubElement(model, 'link', name= link_name) #NAME
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'mass').text = branch_mass_c #MASS
        inertia = ET.SubElement(inertial, 'inertia')
        ET.SubElement(inertia, 'ixx').text = branch_inertial_ixx_c #INERTIAL X
        ET.SubElement(inertia, 'ixy').text = '0'
        ET.SubElement(inertia, 'ixz').text = '0'
        ET.SubElement(inertia, 'iyy').text = branch_inertial_iyy_c #INERTIAL Y
        ET.SubElement(inertia, 'iyz').text = '0'
        ET.SubElement(inertia, 'izz').text = branch_inertial_izz_c #INERTIAL Z
        ET.SubElement(inertial, 'pose').text = '0 0 0 0 -0 0'
        ET.SubElement(link, 'pose').text = link_pose #POSE
        ET.SubElement(link, 'gravity').text = '1'
        ET.SubElement(link, 'self_collide').text = link_colide #COLIDE
        ET.SubElement(link, 'kinematic').text = '0'
        ET.SubElement(link, 'enable_wind').text = '0'
        visual = ET.SubElement(link, 'visual', name='visual')
        ET.SubElement(visual, 'pose').text = '0 0 0 0 -0 0'
        geometry = ET.SubElement(visual, 'geometry')
        mesh = ET.SubElement(geometry, 'mesh')
        ET.SubElement(mesh, 'uri').text = branch_visual #VISUAL MESH
        material = ET.SubElement(visual, 'material')
        ET.SubElement(material, 'lighting').text = '1'
        script = ET.SubElement(material, 'script')
        ET.SubElement(script, 'uri').text = 'file://media/materials/scripts/gazebo.material'
        ET.SubElement(script, 'name').text = 'Gazebo/Grey'
        shader = ET.SubElement(material, 'shader', type='pixel')
        ET.SubElement(shader, 'normal_map').text = '__default__'
        ET.SubElement(material, 'ambient').text = '0.388 0.239 0.102 1' #'0.122 0.443 0.082 1'
        ET.SubElement(material, 'diffuse').text = '0.7 0.7 0.7 1'
        ET.SubElement(material, 'specular').text = '0.01 0.01 0.01 1'
        ET.SubElement(material, 'emissive').text = '0 0 0 1'
        ET.SubElement(visual, 'transparency').text = '0'
        ET.SubElement(visual, 'cast_shadows').text = '1'
        collision = ET.SubElement(link, 'collision', name='collision')
        ET.SubElement(collision, 'laser_retro').text = '0'
        ET.SubElement(collision, 'max_contacts').text = '10'
        ET.SubElement(collision, 'pose').text = '0 0 0 0 -0 0'
        geometry_col = ET.SubElement(collision, 'geometry')
        box = ET.SubElement(geometry_col, 'box')
        ET.SubElement(box, 'size').text = branch_collision_c #COLLISION
        surface = ET.SubElement(collision, 'surface')
        friction = ET.SubElement(surface, 'friction')
        ode_friction = ET.SubElement(friction, 'ode')
        ET.SubElement(ode_friction, 'mu').text = '1'
        ET.SubElement(ode_friction, 'mu2').text = '1'
        ET.SubElement(ode_friction, 'fdir1').text = '0 0 0'
        ET.SubElement(ode_friction, 'slip1').text = '0'
        ET.SubElement(ode_friction, 'slip2').text = '0'
        torsional = ET.SubElement(friction, 'torsional')
        ET.SubElement(torsional, 'coefficient').text = '1'
        ET.SubElement(torsional, 'patch_radius').text = '0'
        ET.SubElement(torsional, 'surface_radius').text = '0'
        ET.SubElement(torsional, 'use_patch_radius').text = '1'
        torsional_ode = ET.SubElement(torsional, 'ode')
        ET.SubElement(torsional_ode, 'slip').text = '0'
        bounce = ET.SubElement(surface, 'bounce')
        ET.SubElement(bounce, 'restitution_coefficient').text = '0'
        ET.SubElement(bounce, 'threshold').text = '1e+06'
        contact = ET.SubElement(surface, 'contact')
        ET.SubElement(contact, 'collide_without_contact').text = '0'
        ET.SubElement(contact, 'collide_without_contact_bitmask').text = '1'
        ET.SubElement(contact, 'collide_bitmask').text = '1'
        contact_ode = ET.SubElement(contact, 'ode')
        ET.SubElement(contact_ode, 'soft_cfm').text = '0'
        ET.SubElement(contact_ode, 'soft_erp').text = '0.2'
        ET.SubElement(contact_ode, 'kp').text = '1e+13'
        ET.SubElement(contact_ode, 'kd').text = '1'
        ET.SubElement(contact_ode, 'max_vel').text = '0.01'
        ET.SubElement(contact_ode, 'min_depth').text = '0'
        contact_bullet = ET.SubElement(contact, 'bullet')
        ET.SubElement(contact_bullet, 'split_impulse').text = '1'
        ET.SubElement(contact_bullet, 'split_impulse_penetration_threshold').text = '-0.01'
        ET.SubElement(contact_bullet, 'soft_cfm').text = '0'
        ET.SubElement(contact_bullet, 'soft_erp').text = '0.2'
        ET.SubElement(contact_bullet, 'kp').text = '1e+13'
        ET.SubElement(contact_bullet, 'kd').text = '1'


        joint_name = f"{k+1}l{e}_{e+1}"
        joint_parent = f"{k+1}l{e}"
        joint_child = f"{k+1}l{e+1}"
        if e == 0:
            joint_parent = 'link_0'
            joint = ET.SubElement(model, 'joint', {'name': joint_name, 'type': 'revolute'}) #NAME
            ET.SubElement(joint, 'parent').text = joint_parent #PARENT
            ET.SubElement(joint, 'child').text = joint_child  #CHILD
            ET.SubElement(joint, 'pose').text = '0 0 -0.02 0 -0 0'
            axis = ET.SubElement(joint, 'axis')
            ET.SubElement(axis, 'xyz').text = '0 0 1'
            limit = ET.SubElement(axis, 'limit')
            ET.SubElement(limit, 'lower').text = '0'
            ET.SubElement(limit, 'upper').text = '0'
            ET.SubElement(limit, 'effort').text = '-1'
            ET.SubElement(limit, 'velocity').text = '-1'
            dynamics = ET.SubElement(axis, 'dynamics')
            ET.SubElement(dynamics, 'spring_reference').text = '0'
            ET.SubElement(dynamics, 'spring_stiffness').text = '0'
            ET.SubElement(dynamics, 'damping').text = '0'
            ET.SubElement(dynamics, 'friction').text = '0'
            physics = ET.SubElement(joint, 'physics')
            ode = ET.SubElement(physics, 'ode')
            ode_limit = ET.SubElement(ode, 'limit')
            ET.SubElement(ode_limit, 'cfm').text = '0'
            ET.SubElement(ode_limit, 'erp').text = '0.2'
            suspension = ET.SubElement(ode, 'suspension')
            ET.SubElement(suspension, 'cfm').text = '0'
            ET.SubElement(suspension, 'erp').text = '0.2'
        else:
            joint = ET.SubElement(model, 'joint', {'name': joint_name, 'type': 'universal'}) #NAME
            ET.SubElement(joint, 'parent').text = joint_parent #PARENT
            ET.SubElement(joint, 'child').text = joint_child #CHILD
            ET.SubElement(joint, 'pose').text = '0 0 -0.02 0 -0 0'
            axis = ET.SubElement(joint, 'axis')
            ET.SubElement(axis, 'xyz').text = '1 0 0'
            limit1 = ET.SubElement(axis, 'limit')
            ET.SubElement(limit1, 'lower').text = '-1.79769e+308'
            ET.SubElement(limit1, 'upper').text = '1.79769e+308'
            ET.SubElement(limit1, 'effort').text = '-1'
            ET.SubElement(limit1, 'velocity').text = '-1'
            dynamics1 = ET.SubElement(axis, 'dynamics')
            ET.SubElement(dynamics1, 'spring_reference').text = '0'
            ET.SubElement(dynamics1, 'spring_stiffness').text = branch_stifness_c #STIFFNESS AXIS 1
            ET.SubElement(dynamics1, 'damping').text = branch_damping_c #DAMPING AXIS 2
            ET.SubElement(dynamics1, 'friction').text = '0'
            axis2 = ET.SubElement(joint, 'axis2')
            ET.SubElement(axis2, 'xyz').text = '0 1 0'
            limit2 = ET.SubElement(axis2, 'limit')
            ET.SubElement(limit2, 'lower').text = '-1.79769e+308'
            ET.SubElement(limit2, 'upper').text = '1.79769e+308'
            ET.SubElement(limit2, 'effort').text = '-1'
            ET.SubElement(limit2, 'velocity').text = '-1'
            dynamics2 = ET.SubElement(axis2, 'dynamics')
            ET.SubElement(dynamics2, 'spring_reference').text = '0'
            ET.SubElement(dynamics2, 'spring_stiffness').text = branch_stifness_c #STIFFNESS AXIS 1
            ET.SubElement(dynamics2, 'damping').text = branch_damping_c #DAMPING AXIS 2
            ET.SubElement(dynamics2, 'friction').text = '0'
            physics = ET.SubElement(joint, 'physics')
            ode = ET.SubElement(physics, 'ode')
            ode_limit = ET.SubElement(ode, 'limit')
            ET.SubElement(ode_limit, 'cfm').text = '0'
            ET.SubElement(ode_limit, 'erp').text = '0.2'
            suspension = ET.SubElement(ode, 'suspension')
            ET.SubElement(suspension, 'cfm').text = '0'
            ET.SubElement(suspension, 'erp').text = '0.2'
    names_terminals.append(name_terminal)

for e in range(0, n_leaf):
    factor = n_links[e]
    mass = distribution_random_proportional([factor],0,links_max_n,8,leaf_min_mass,leaf_max_mass,0)
    scale_visual = distribution_random_proportional([factor],0,links_max_n,8,0,leaf_max_scale_visual,0)
    scale_collision = distribution_random_proportional([factor],0,links_max_n,8,0,leaf_max_scale_collision,0)
    factor = n_links[e]
    poses_leaf = []
    terminal = center_sphere(branch_length/2,(poses_link[e][factor-1][0],poses_link[e][factor-1][1],poses_link[e][factor-1][2]),poses_link[e][factor-1][3],poses_link[e][factor-1][4] + 1.570796,poses_link[e][factor-1][5])
    for j in range(0,3):
        pose_leaf = []
        roll = poses_link[e][factor-1][3]
        pitch = poses_link[e][factor-1][4] 
        yaw = poses_link[e][factor-1][5] - 1.570796 + (1.570796 * j)
        centro = center_sphere( branch_visual_diameter/2, terminal, roll, pitch + 1.570796, yaw)
        x, y, z = centro
        pose_leaf.append(round(x, decimals))
        pose_leaf.append(round(y, decimals))
        pose_leaf.append(round(z, decimals))
        pose_leaf.append(round(roll,decimals))
        pose_leaf.append(round(pitch ,decimals))
        pose_leaf.append(round(yaw, decimals))
        if j==0 or j==2:
            pose_leaf[5] = round(yaw + 3.14159265, decimals)
            if factor > leaf_links_open:
                pose_leaf[4] = 1.570796
            else:
                pose_leaf[4] = pitch - 0.5
        poses_leaf.append(pose_leaf)


    for k in range(0,3):

        link_name = f"{e+1}leaf{k+1}"
        link_pose = f"{poses_leaf[k][0]} {poses_leaf[k][1]} {poses_leaf[k][2]} {poses_leaf[k][3]} {poses_leaf[k][4]} {poses_leaf[k][5]}"
        leaf_mass_c = f"{mass[0]}"
        leaf_scale_visual_c = f"{scale_visual[0]} {scale_visual[0]} {scale_visual[0]}"
        leaf_scale_collision_c = f"{scale_collision[0]} {scale_collision[0]} {scale_collision[0]}"
        leaf_stifness_c = f"{leaf_stifness}"
        leaf_damping_c = f"{leaf_damping}"
        link_colide = '0' if factor <= 2 else '1'
        leaf_mesh_pose = '0 0 0 3.14159265 -1.570796 0'
        if factor > leaf_links_open:
            if k == 0:
                leaf_mesh_pose = f"0 0 0 {1.570796 + poses_link[e][factor-1][4]} -1.570796 0"
            if k == 2:
                leaf_mesh_pose = f"0 0 0 {-1.570796 - poses_link[e][factor-1][4]} -1.570796 0"

        link = ET.SubElement(model, 'link', name= link_name) #NAME
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'mass').text = leaf_mass_c #MASS
        inertia = ET.SubElement(inertial, 'inertia')
        ET.SubElement(inertia, 'ixx').text = '2.2e-07'
        ET.SubElement(inertia, 'ixy').text = '0'
        ET.SubElement(inertia, 'ixz').text = '0'
        ET.SubElement(inertia, 'iyy').text = '2.2e-07'
        ET.SubElement(inertia, 'iyz').text = '0'
        ET.SubElement(inertia, 'izz').text = '1e-08'
        ET.SubElement(inertial, 'pose').text = '0 0 0.02 0 -0 0'
        ET.SubElement(link, 'pose').text = link_pose #POSE
        ET.SubElement(link, 'gravity').text = '1'
        ET.SubElement(link, 'self_collide').text = link_colide # COLLISIONS
        ET.SubElement(link, 'kinematic').text = '0'
        ET.SubElement(link, 'enable_wind').text = '0'
        visual = ET.SubElement(link, 'visual', name='visual')
        ET.SubElement(visual, 'pose').text = leaf_mesh_pose #'0 0 0 3.14159265 -1.570796 0'
        geometry = ET.SubElement(visual, 'geometry')
        mesh = ET.SubElement(geometry, 'mesh')
        ET.SubElement(mesh, 'uri').text = leaf_visual #VISUAL MESH
        ET.SubElement(mesh, 'scale').text = leaf_scale_visual_c #SCALE VISUAL
        ET.SubElement(visual, 'transparency').text = '0'
        ET.SubElement(visual, 'cast_shadows').text = '1'
        collision = ET.SubElement(link, 'collision', name='collision')
        ET.SubElement(collision, 'laser_retro').text = '0'
        ET.SubElement(collision, 'max_contacts').text = '10'
        ET.SubElement(collision, 'pose').text = leaf_mesh_pose #'0 0 0 3.14159265 -1.570796 0'
        geometry_col = ET.SubElement(collision, 'geometry')
        mesh_col = ET.SubElement(geometry_col, 'mesh')
        ET.SubElement(mesh_col, 'uri').text = leaf_visual #COLLISION MESH
        ET.SubElement(mesh_col, 'scale').text = leaf_scale_collision_c #SCALE COLLISION
        surface = ET.SubElement(collision, 'surface')
        friction = ET.SubElement(surface, 'friction')
        ode_friction = ET.SubElement(friction, 'ode')
        ET.SubElement(ode_friction, 'mu').text = '1'
        ET.SubElement(ode_friction, 'mu2').text = '1'
        ET.SubElement(ode_friction, 'fdir1').text = '0 0 0'
        ET.SubElement(ode_friction, 'slip1').text = '0'
        ET.SubElement(ode_friction, 'slip2').text = '0'
        torsional = ET.SubElement(friction, 'torsional')
        ET.SubElement(torsional, 'coefficient').text = '1'
        ET.SubElement(torsional, 'patch_radius').text = '0'
        ET.SubElement(torsional, 'surface_radius').text = '0'
        ET.SubElement(torsional, 'use_patch_radius').text = '1'
        torsional_ode = ET.SubElement(torsional, 'ode')
        ET.SubElement(torsional_ode, 'slip').text = '0'
        bounce = ET.SubElement(surface, 'bounce')
        ET.SubElement(bounce, 'restitution_coefficient').text = '0'
        ET.SubElement(bounce, 'threshold').text = '1e+06'
        contact = ET.SubElement(surface, 'contact')
        ET.SubElement(contact, 'collide_without_contact').text = '0'
        ET.SubElement(contact, 'collide_without_contact_bitmask').text = '1'
        ET.SubElement(contact, 'collide_bitmask').text = '1'
        contact_ode = ET.SubElement(contact, 'ode')
        ET.SubElement(contact_ode, 'soft_cfm').text = '0'
        ET.SubElement(contact_ode, 'soft_erp').text = '0.2'
        ET.SubElement(contact_ode, 'kp').text = '1e+13'
        ET.SubElement(contact_ode, 'kd').text = '1'
        ET.SubElement(contact_ode, 'max_vel').text = '0.01'
        ET.SubElement(contact_ode, 'min_depth').text = '0'
        contact_bullet = ET.SubElement(contact, 'bullet')
        ET.SubElement(contact_bullet, 'split_impulse').text = '1'
        ET.SubElement(contact_bullet, 'split_impulse_penetration_threshold').text = '-0.01'
        ET.SubElement(contact_bullet, 'soft_cfm').text = '0'
        ET.SubElement(contact_bullet, 'soft_erp').text = '0.2'
        ET.SubElement(contact_bullet, 'kp').text = '1e+13'
        ET.SubElement(contact_bullet, 'kd').text = '1'

        joint_name = f"{e+1}l{factor}_leaf{k+1}"
        joint_parent = f"{e+1}l{factor}"
        joint_child = f"{e+1}leaf{k+1}"
        
        joint = ET.SubElement(model, 'joint', {'name': joint_name, 'type': 'universal'}) #NAME
        ET.SubElement(joint, 'parent').text = joint_parent #PARENT
        ET.SubElement(joint, 'child').text = joint_child #CHILD
        ET.SubElement(joint, 'pose').text = '0 0 -0.02 0 -0 0'
        axis = ET.SubElement(joint, 'axis')
        ET.SubElement(axis, 'xyz').text = '1 0 0'
        limit1 = ET.SubElement(axis, 'limit')
        ET.SubElement(limit1, 'lower').text = '-1.79769e+308'
        ET.SubElement(limit1, 'upper').text = '1.79769e+308'
        ET.SubElement(limit1, 'effort').text = '-1'
        ET.SubElement(limit1, 'velocity').text = '-1'
        dynamics1 = ET.SubElement(axis, 'dynamics')
        ET.SubElement(dynamics1, 'spring_reference').text = '0'
        ET.SubElement(dynamics1, 'spring_stiffness').text = leaf_stifness_c #STIFFNESS AXIS 1
        ET.SubElement(dynamics1, 'damping').text = leaf_damping_c #DAMPING AXIS 1
        ET.SubElement(dynamics1, 'friction').text = '0'
        axis2 = ET.SubElement(joint, 'axis2')
        ET.SubElement(axis2, 'xyz').text = '0 1 0'
        limit2 = ET.SubElement(axis2, 'limit')
        ET.SubElement(limit2, 'lower').text = '-1.79769e+308'
        ET.SubElement(limit2, 'upper').text = '1.79769e+308'
        ET.SubElement(limit2, 'effort').text = '-1'
        ET.SubElement(limit2, 'velocity').text = '-1'
        dynamics2 = ET.SubElement(axis2, 'dynamics')
        ET.SubElement(dynamics2, 'spring_reference').text = '0'
        ET.SubElement(dynamics2, 'spring_stiffness').text = leaf_stifness_c #STIFFNESS AXIS 1
        ET.SubElement(dynamics2, 'damping').text = leaf_damping_c #DAMPING AXIS 1
        ET.SubElement(dynamics2, 'friction').text = '0'
        physics = ET.SubElement(joint, 'physics')
        ode = ET.SubElement(physics, 'ode')
        ode_limit = ET.SubElement(ode, 'limit')
        ET.SubElement(ode_limit, 'cfm').text = '0'
        ET.SubElement(ode_limit, 'erp').text = '0.2'
        suspension = ET.SubElement(ode, 'suspension')
        ET.SubElement(suspension, 'cfm').text = '0'
        ET.SubElement(suspension, 'erp').text = '0.2'

terminal_flower = []
names_terminal_flower = []
factor_terminal_flower = []
terminal_branch_ids = []
branch_ranges = (generate_branch_ranges(
    range(n_leaf, len(n_links)), *(args.branch_ripeness_range or (40, 70)),
    step=args.branch_ripeness_step, window=args.branch_ripeness_window,
    rng=berry_rng, exact=args.branch_ripeness) if ripeness_selector else {})
if branch_ranges:
    (Path(path_sdf) / 'branch_ripeness_ranges.json').write_text(
        json.dumps({str(branch): list(bounds) for branch, bounds in branch_ranges.items()}, indent=2) + '\n',
        encoding='utf-8')
for e in range(n_leaf, len(n_links)):
    n_flowers = random.randint(2,4)

    more_pitch = random.uniform(0.1, 0.5)
    more_yaw = random.uniform(-0.7, 0.7)
    factor = n_links[e]
    if factor < 4:
        inflo_stiffness = 0.01
        inflo_damping = 0.00005
    if factor >= 4 and factor < 5:
        inflo_stiffness = 0.007
        inflo_damping = 0.00004
    if factor >= 5:
        inflo_stiffness = 0.005
        inflo_damping = 0.00002
        

    if n_flowers == 0:
        n_2 = 2
        n_1 = 3
        factor = n_links[e]
        x, y, z  = center_sphere(branch_length/2,(poses_link[e][factor-1][0],poses_link[e][factor-1][1],poses_link[e][factor-1][2]),poses_link[e][factor-1][3],poses_link[e][factor-1][4] + 1.570796,poses_link[e][factor-1][5])
        setpoint = [x,y,z,poses_link[e][factor-1][3],poses_link[e][factor-1][4],poses_link[e][factor-1][5]]
        link_parent_name = names_terminals[e]
        poses_inflo = poses_branch_matrix(n_2, setpoint, branch_length/2, decimals)
        parent = xml_branch(poses_inflo, link_parent_name, 0.02, visual_mesh_2, 0, inflo_stiffness, inflo_damping)

        x, y, z  = center_sphere(branch_length/4,(poses_inflo[n_2-1][0],poses_inflo[n_2-1][1],poses_inflo[n_2-1][2]),poses_inflo[n_2-1][3],poses_inflo[n_2-1][4] + 1.570796,poses_inflo[n_2-1][5])
        setpoint = [x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4],poses_inflo[n_2-1][5]]
        link_parent_name = parent
        poses_inflo = poses_branch_matrix(n_1, setpoint, branch_length/4, decimals)
        parent = xml_branch(poses_inflo, link_parent_name, 0.01, visual_mesh_1, 0, inflo_stiffness, inflo_damping)
    
        x, y, z  = center_sphere(branch_length/8,(poses_inflo[n_1-1][0],poses_inflo[n_1-1][1],poses_inflo[n_1-1][2]),poses_inflo[n_1-1][3],poses_inflo[n_1-1][4] + 1.570796,poses_inflo[n_1-1][5])
        terminal_flower.append([x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4],poses_inflo[n_2-1][5]])
        names_terminal_flower.append(parent)
        factor_terminal_flower.append(factor)
        terminal_branch_ids.append(e)

    if n_flowers == 1:

        n_2 = 2
        n_1 = 3
        factor = n_links[e]
        x, y, z  = center_sphere(branch_length/2,(poses_link[e][factor-1][0],poses_link[e][factor-1][1],poses_link[e][factor-1][2]),poses_link[e][factor-1][3],poses_link[e][factor-1][4] + 1.570796,poses_link[e][factor-1][5])
        setpoint = [x,y,z,poses_link[e][factor-1][3],poses_link[e][factor-1][4] + more_pitch ,poses_link[e][factor-1][5] + more_yaw]
        link_parent_name = names_terminals[e]
        poses_inflo = poses_branch_matrix(n_2, setpoint, branch_length/2, decimals)
        parent = xml_branch(poses_inflo, link_parent_name, 0.02, visual_mesh_2, 0, inflo_stiffness, inflo_damping)

        x, y, z  = center_sphere(branch_length/4,(poses_inflo[n_2-1][0],poses_inflo[n_2-1][1],poses_inflo[n_2-1][2]),poses_inflo[n_2-1][3],poses_inflo[n_2-1][4] + 1.570796,poses_inflo[n_2-1][5])
        setpoint = [x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4],poses_inflo[n_2-1][5]]
        link_parent_name = parent
        poses_inflo = poses_branch_matrix(n_1, setpoint, branch_length/4, decimals)
        parent = xml_branch(poses_inflo, link_parent_name, 0.01, visual_mesh_1, 0, inflo_stiffness, inflo_damping)

        x, y, z  = center_sphere(branch_length/8,(poses_inflo[n_1-1][0],poses_inflo[n_1-1][1],poses_inflo[n_1-1][2]),poses_inflo[n_1-1][3],poses_inflo[n_1-1][4] + 1.570796,poses_inflo[n_1-1][5])
        terminal_flower.append([x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4],poses_inflo[n_2-1][5]])
        names_terminal_flower.append(parent)
        factor_terminal_flower.append(factor)
        terminal_branch_ids.append(e)


        n_2 = 2
        n_1 = 3
        factor = n_links[e]
        x, y, z  = center_sphere(branch_length/2,(poses_link[e][factor-1][0],poses_link[e][factor-1][1],poses_link[e][factor-1][2]),poses_link[e][factor-1][3],poses_link[e][factor-1][4] + 1.570796,poses_link[e][factor-1][5])
        setpoint = [x,y,z,poses_link[e][factor-1][3],poses_link[e][factor-1][4] - more_pitch ,poses_link[e][factor-1][5] - more_yaw]
        link_parent_name = names_terminals[e]
        poses_inflo = poses_branch_matrix(n_2, setpoint, branch_length/2, decimals)
        parent = xml_branch(poses_inflo, link_parent_name, 0.02, visual_mesh_2, 1, inflo_stiffness, inflo_damping)

        x, y, z  = center_sphere(branch_length/4,(poses_inflo[n_2-1][0],poses_inflo[n_2-1][1],poses_inflo[n_2-1][2]),poses_inflo[n_2-1][3],poses_inflo[n_2-1][4] + 1.570796,poses_inflo[n_2-1][5])
        setpoint = [x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4],poses_inflo[n_2-1][5]]
        link_parent_name = parent
        poses_inflo = poses_branch_matrix(n_1, setpoint, branch_length/4, decimals)
        parent = xml_branch(poses_inflo, link_parent_name, 0.01, visual_mesh_1, 1, inflo_stiffness, inflo_damping)

        x, y, z  = center_sphere(branch_length/8,(poses_inflo[n_1-1][0],poses_inflo[n_1-1][1],poses_inflo[n_1-1][2]),poses_inflo[n_1-1][3],poses_inflo[n_1-1][4] + 1.570796,poses_inflo[n_1-1][5])
        terminal_flower.append([x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4],poses_inflo[n_2-1][5]])
        names_terminal_flower.append(parent)
        factor_terminal_flower.append(factor)
        terminal_branch_ids.append(e)

    if n_flowers == 2:

        n_2 = 2
        n_1 = 3
        factor = n_links[e]
        x, y, z  = center_sphere(branch_length/2,(poses_link[e][factor-1][0],poses_link[e][factor-1][1],poses_link[e][factor-1][2]),poses_link[e][factor-1][3],poses_link[e][factor-1][4] + 1.570796,poses_link[e][factor-1][5])
        setpoint = [x,y,z,poses_link[e][factor-1][3],poses_link[e][factor-1][4] + more_pitch ,poses_link[e][factor-1][5] + more_yaw]
        link_parent_name = names_terminals[e]
        poses_inflo = poses_branch_matrix(n_2, setpoint, branch_length/2, decimals)
        parent = xml_branch(poses_inflo, link_parent_name, 0.02, visual_mesh_2, 0, inflo_stiffness, inflo_damping)

        x, y, z  = center_sphere(branch_length/4,(poses_inflo[n_2-1][0],poses_inflo[n_2-1][1],poses_inflo[n_2-1][2]),poses_inflo[n_2-1][3],poses_inflo[n_2-1][4] + 1.570796,poses_inflo[n_2-1][5])
        setpoint = [x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4],poses_inflo[n_2-1][5]]
        link_parent_name = parent
        poses_inflo = poses_branch_matrix(n_1, setpoint, branch_length/4, decimals)
        parent = xml_branch(poses_inflo, link_parent_name, 0.01, visual_mesh_1, 0, inflo_stiffness, inflo_damping)

        x, y, z  = center_sphere(branch_length/8,(poses_inflo[n_1-1][0],poses_inflo[n_1-1][1],poses_inflo[n_1-1][2]),poses_inflo[n_1-1][3],poses_inflo[n_1-1][4] + 1.570796,poses_inflo[n_1-1][5])
        terminal_flower.append([x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4],poses_inflo[n_2-1][5]])
        names_terminal_flower.append(parent)
        factor_terminal_flower.append(factor)
        terminal_branch_ids.append(e)

        more_pitch = random.uniform(0.1, 0.5)
        more_yaw = random.uniform(0.1, 0.7)

        n_2 = 2
        n_1 = 3
        factor = n_links[e]
        x, y, z  = center_sphere(branch_length/2,(poses_link[e][factor-1][0],poses_link[e][factor-1][1],poses_link[e][factor-1][2]),poses_link[e][factor-1][3],poses_link[e][factor-1][4] + 1.570796,poses_link[e][factor-1][5])
        setpoint = [x,y,z,poses_link[e][factor-1][3],poses_link[e][factor-1][4] - more_pitch ,poses_link[e][factor-1][5] - more_yaw]
        link_parent_name = names_terminals[e]
        poses_inflo = poses_branch_matrix(n_2, setpoint, branch_length/2, decimals)
        parent = xml_branch(poses_inflo, link_parent_name, 0.02, visual_mesh_2, 1, inflo_stiffness, inflo_damping)

        x, y, z  = center_sphere(branch_length/4,(poses_inflo[n_2-1][0],poses_inflo[n_2-1][1],poses_inflo[n_2-1][2]),poses_inflo[n_2-1][3],poses_inflo[n_2-1][4] + 1.570796,poses_inflo[n_2-1][5])
        setpoint = [x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4] + 0.3,poses_inflo[n_2-1][5] + 0.3]
        link_parent_name = parent
        poses_inflo = poses_branch_matrix(n_1, setpoint, branch_length/4, decimals)
        parent = xml_branch(poses_inflo, link_parent_name, 0.01, visual_mesh_1, 1, inflo_stiffness, inflo_damping)

        x, y, z  = center_sphere(branch_length/8,(poses_inflo[n_1-1][0],poses_inflo[n_1-1][1],poses_inflo[n_1-1][2]),poses_inflo[n_1-1][3],poses_inflo[n_1-1][4] + 1.570796,poses_inflo[n_1-1][5])
        terminal_flower.append([x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4],poses_inflo[n_2-1][5]])
        names_terminal_flower.append(parent)
        factor_terminal_flower.append(factor)
        terminal_branch_ids.append(e)


        x, y, z  = center_sphere(branch_length/2,(poses_link[e][factor-1][0],poses_link[e][factor-1][1],poses_link[e][factor-1][2]),poses_link[e][factor-1][3],poses_link[e][factor-1][4] + 1.570796,poses_link[e][factor-1][5])
        setpoint = [x,y,z,poses_link[e][factor-1][3],poses_link[e][factor-1][4] - more_pitch ,poses_link[e][factor-1][5] - more_yaw]
        link_parent_name = names_terminals[e]
        poses_inflo = poses_branch_matrix(n_2, setpoint, branch_length/2, decimals)
        x, y, z  = center_sphere(branch_length/4,(poses_inflo[n_2-1][0],poses_inflo[n_2-1][1],poses_inflo[n_2-1][2]),poses_inflo[n_2-1][3],poses_inflo[n_2-1][4] + 1.570796,poses_inflo[n_2-1][5])
        setpoint = [x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4] - 0.3,poses_inflo[n_2-1][5] - 0.3]
        link_parent_name = parent
        poses_inflo = poses_branch_matrix(n_1, setpoint, branch_length/4, decimals)
        parent = xml_branch(poses_inflo, link_parent_name, 0.01, visual_mesh_1, 2, inflo_stiffness, inflo_damping)

        x, y, z  = center_sphere(branch_length/8,(poses_inflo[n_1-1][0],poses_inflo[n_1-1][1],poses_inflo[n_1-1][2]),poses_inflo[n_1-1][3],poses_inflo[n_1-1][4] + 1.570796,poses_inflo[n_1-1][5])
        terminal_flower.append([x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4],poses_inflo[n_2-1][5]])
        names_terminal_flower.append(parent)
        factor_terminal_flower.append(factor)
        terminal_branch_ids.append(e)

    if n_flowers == 3:

        n_2 = 2
        n_1 = 3
        factor = n_links[e]
        x, y, z  = center_sphere(branch_length/2,(poses_link[e][factor-1][0],poses_link[e][factor-1][1],poses_link[e][factor-1][2]),poses_link[e][factor-1][3],poses_link[e][factor-1][4] + 1.570796,poses_link[e][factor-1][5])
        setpoint = [x,y,z,poses_link[e][factor-1][3],poses_link[e][factor-1][4] + more_pitch ,poses_link[e][factor-1][5] + more_yaw]
        link_parent_name = names_terminals[e]
        poses_inflo = poses_branch_matrix(n_2, setpoint, branch_length/2, decimals)
        parent = xml_branch(poses_inflo, link_parent_name, 0.02, visual_mesh_2, 0, inflo_stiffness, inflo_damping)

        x, y, z  = center_sphere(branch_length/4,(poses_inflo[n_2-1][0],poses_inflo[n_2-1][1],poses_inflo[n_2-1][2]),poses_inflo[n_2-1][3],poses_inflo[n_2-1][4] + 1.570796,poses_inflo[n_2-1][5])
        setpoint = [x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4]- more_pitch,poses_inflo[n_2-1][5]- more_yaw]
        link_parent_name = parent
        poses_inflo = poses_branch_matrix(n_1, setpoint, branch_length/4, decimals)
        parent = xml_branch(poses_inflo, link_parent_name, 0.01, visual_mesh_1, 0, inflo_stiffness, inflo_damping)

        x, y, z  = center_sphere(branch_length/8,(poses_inflo[n_1-1][0],poses_inflo[n_1-1][1],poses_inflo[n_1-1][2]),poses_inflo[n_1-1][3],poses_inflo[n_1-1][4] + 1.570796,poses_inflo[n_1-1][5])
        terminal_flower.append([x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4],poses_inflo[n_2-1][5]])
        names_terminal_flower.append(parent)
        factor_terminal_flower.append(factor)
        terminal_branch_ids.append(e)



        x, y, z  = center_sphere(branch_length/2,(poses_link[e][factor-1][0],poses_link[e][factor-1][1],poses_link[e][factor-1][2]),poses_link[e][factor-1][3],poses_link[e][factor-1][4] + 1.570796,poses_link[e][factor-1][5])
        setpoint = [x,y,z,poses_link[e][factor-1][3],poses_link[e][factor-1][4] + more_pitch ,poses_link[e][factor-1][5] + more_yaw]
        link_parent_name = names_terminals[e]
        poses_inflo = poses_branch_matrix(n_2, setpoint, branch_length/2, decimals)
        x, y, z  = center_sphere(branch_length/4,(poses_inflo[n_2-1][0],poses_inflo[n_2-1][1],poses_inflo[n_2-1][2]),poses_inflo[n_2-1][3],poses_inflo[n_2-1][4] + 1.570796,poses_inflo[n_2-1][5])
        setpoint = [x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4] + more_pitch,poses_inflo[n_2-1][5] + more_yaw]
        link_parent_name = parent
        poses_inflo = poses_branch_matrix(n_1, setpoint, branch_length/4, decimals)
        parent = xml_branch(poses_inflo, link_parent_name, 0.01, visual_mesh_1, 3, inflo_stiffness, inflo_damping)

        x, y, z  = center_sphere(branch_length/8,(poses_inflo[n_1-1][0],poses_inflo[n_1-1][1],poses_inflo[n_1-1][2]),poses_inflo[n_1-1][3],poses_inflo[n_1-1][4] + 1.570796,poses_inflo[n_1-1][5])
        terminal_flower.append([x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4],poses_inflo[n_2-1][5]])
        names_terminal_flower.append(parent)
        factor_terminal_flower.append(factor)
        terminal_branch_ids.append(e)

        
        n_2 = 2
        n_1 = 3
        more_pitch = random.uniform(0.1, 0.5)
        more_yaw = random.uniform(-0.7, 0.7)

        factor = n_links[e]
        x, y, z  = center_sphere(branch_length/2,(poses_link[e][factor-1][0],poses_link[e][factor-1][1],poses_link[e][factor-1][2]),poses_link[e][factor-1][3],poses_link[e][factor-1][4] + 1.570796,poses_link[e][factor-1][5])
        setpoint = [x,y,z,poses_link[e][factor-1][3],poses_link[e][factor-1][4] - 0.3 ,poses_link[e][factor-1][5] - 0.3]
        link_parent_name = names_terminals[e]
        poses_inflo = poses_branch_matrix(n_2, setpoint, branch_length/2, decimals)
        parent = xml_branch(poses_inflo, link_parent_name, 0.02, visual_mesh_2, 1, inflo_stiffness, inflo_damping)

        x, y, z  = center_sphere(branch_length/4,(poses_inflo[n_2-1][0],poses_inflo[n_2-1][1],poses_inflo[n_2-1][2]),poses_inflo[n_2-1][3],poses_inflo[n_2-1][4] + 1.570796,poses_inflo[n_2-1][5])
        setpoint = [x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4] + 0.3,poses_inflo[n_2-1][5] + 0.3]
        link_parent_name = parent
        poses_inflo = poses_branch_matrix(n_1, setpoint, branch_length/4, decimals)
        parent = xml_branch(poses_inflo, link_parent_name, 0.01, visual_mesh_1, 1, inflo_stiffness, inflo_damping)

        x, y, z  = center_sphere(branch_length/8,(poses_inflo[n_1-1][0],poses_inflo[n_1-1][1],poses_inflo[n_1-1][2]),poses_inflo[n_1-1][3],poses_inflo[n_1-1][4] + 1.570796,poses_inflo[n_1-1][5])
        terminal_flower.append([x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4],poses_inflo[n_2-1][5]])
        names_terminal_flower.append(parent)
        factor_terminal_flower.append(factor)
        terminal_branch_ids.append(e)


        x, y, z  = center_sphere(branch_length/2,(poses_link[e][factor-1][0],poses_link[e][factor-1][1],poses_link[e][factor-1][2]),poses_link[e][factor-1][3],poses_link[e][factor-1][4] + 1.570796,poses_link[e][factor-1][5])
        setpoint = [x,y,z,poses_link[e][factor-1][3],poses_link[e][factor-1][4] - 0.3 ,poses_link[e][factor-1][5] - 0.3]
        link_parent_name = names_terminals[e]
        poses_inflo = poses_branch_matrix(n_2, setpoint, branch_length/2, decimals)
        x, y, z  = center_sphere(branch_length/4,(poses_inflo[n_2-1][0],poses_inflo[n_2-1][1],poses_inflo[n_2-1][2]),poses_inflo[n_2-1][3],poses_inflo[n_2-1][4] + 1.570796,poses_inflo[n_2-1][5])
        setpoint = [x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4] - 0.3,poses_inflo[n_2-1][5] - 0.3]
        link_parent_name = parent
        poses_inflo = poses_branch_matrix(n_1, setpoint, branch_length/4, decimals)
        parent = xml_branch(poses_inflo, link_parent_name, 0.01, visual_mesh_1, 2, inflo_stiffness, inflo_damping)

        x, y, z  = center_sphere(branch_length/8,(poses_inflo[n_1-1][0],poses_inflo[n_1-1][1],poses_inflo[n_1-1][2]),poses_inflo[n_1-1][3],poses_inflo[n_1-1][4] + 1.570796,poses_inflo[n_1-1][5])
        terminal_flower.append([x,y,z,poses_inflo[n_2-1][3],poses_inflo[n_2-1][4],poses_inflo[n_2-1][5]])
        names_terminal_flower.append(parent)
        factor_terminal_flower.append(factor)
        terminal_branch_ids.append(e)

for e in range(0, len(names_terminal_flower)):
    factor = factor_terminal_flower[e]
    if factor < 4:
        mass = distribution_random_proportional([factor],0,links_max_n,8,flower_min_mass,flower_max_mass,0)
        scale_visual = distribution_random_proportional([factor],0,links_max_n,8,0,flower_max_scale_visual,0)
        scale_collision = distribution_random_proportional([factor],0,links_max_n,8,0,flower_max_scale_collision,0)
        leaf_visual = flower_visual
        leaf_mesh_pose = '0 0 -0.02 0 0 0'
    if factor >= 4 and factor < 5:
        mass = distribution_random_proportional([factor],0,links_max_n,8,green_min_mass,green_max_mass,0)
        scale_visual = distribution_random_proportional([factor],0,links_max_n,8,0,green_max_scale_visual,0)
        scale_collision = distribution_random_proportional([factor],0,links_max_n,8,0,green_max_scale_collision,0)
        scalecalyx = 0.05 * 2 * factor
        scalecalyx = f"{scalecalyx} {scalecalyx} {scalecalyx}"
        leaf_visual = green_visual
        leaf_mesh_pose = '0 0 -0.015 0 3.141593 0'
    if factor >= 5:
        mass = distribution_random_proportional([factor],0,links_max_n,8,fruit_min_mass,fruit_max_mass,0)
        scale_visual = distribution_random_proportional([factor],0,links_max_n,8,0,fruit_max_scale_visual,0)
        scale_collision = distribution_random_proportional([factor],0,links_max_n,8,0,fruit_max_scale_collision,0)
        scalecalyx = 0.05 * 2* factor
        scalecalyx = f"{scalecalyx} {scalecalyx} {scalecalyx}"
        leaf_visual = fruit_visual
        leaf_mesh_pose = '0 0 -0.01 0 3.141593 0'

    # Blender bodies are Z-up, tip-down, with an arbitrary source origin.
    # Fit their width to the existing ~0.1 m reference mesh before plant scaling.
    pool = blender_berries if factor >= 5 else green_blender_berries if factor >= 4 else []
    if factor >= 5 and ripeness_selector:
        selection = ripeness_selector.select(branch_ranges[terminal_branch_ids[e]],
                                              args.branch_ripeness_step)
        berry = selection.asset
    elif pool:
        position = berry_pool_positions[id(pool)]
        if position >= len(pool):
            berry_rng.shuffle(pool)
            position = 0
        berry = pool[position]
        berry_pool_positions[id(pool)] = position + 1
    if pool:
        normalized_scale, leaf_mesh_pose = berry.fit(0.1 * scale_visual[0])
        leaf_visual = str(berry.path)
        scale_visual = [normalized_scale]
        scale_collision = [normalized_scale]

    terminal = center_sphere(branch_length/2,(terminal_flower[e][0],terminal_flower[e][1],terminal_flower[e][2]),terminal_flower[e][3],terminal_flower[e][4] + 1.570796,terminal_flower[e][5])

    pose_leaf = []
    roll = terminal_flower[e][3]
    pitch = terminal_flower[e][4] 
    yaw = terminal_flower[e][5]
    centro = center_sphere( branch_visual_diameter/2, terminal, roll, pitch + 1.570796, yaw)
    x, y, z = centro
    pose_leaf.append(round(x, decimals))
    pose_leaf.append(round(y, decimals))
    pose_leaf.append(round(z, decimals))
    pose_leaf.append(round(roll,decimals))
    pose_leaf.append(round(pitch ,decimals))
    pose_leaf.append(round(yaw, decimals))



    link_name = f"fruit{e+1}"
    link_pose = f"{pose_leaf[0]} {pose_leaf[1]} {pose_leaf[2]} {pose_leaf[3]} {pose_leaf[4]} {pose_leaf[5]}"
    leaf_mass_c = f"{mass[0]}"
    leaf_scale_visual_c = f"{scale_visual[0]} {scale_visual[0]} {scale_visual[0]}"
    leaf_scale_collision_c = f"{scale_collision[0]} {scale_collision[0]} {scale_collision[0]}"
    leaf_stifness_c = f"{leaf_stifness}"
    leaf_damping_c = f"{leaf_damping}"
    link_colide = '1'

    link = ET.SubElement(model, 'link', name= link_name) #NAME
    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'mass').text = leaf_mass_c #MASS
    inertia = ET.SubElement(inertial, 'inertia')
    ET.SubElement(inertia, 'ixx').text = '2.2e-07'
    ET.SubElement(inertia, 'ixy').text = '0'
    ET.SubElement(inertia, 'ixz').text = '0'
    ET.SubElement(inertia, 'iyy').text = '2.2e-07'
    ET.SubElement(inertia, 'iyz').text = '0'
    ET.SubElement(inertia, 'izz').text = '1e-08'
    ET.SubElement(inertial, 'pose').text = '0 0 0.02 0 -0 0'
    if pool:
        # Approximate the normalized body as an ellipsoid for its inertia.
        radii = [(berry.high[i] - berry.low[i]) * normalized_scale / 2 for i in range(3)]
        for tag, a, b in (('ixx', 1, 2), ('iyy', 0, 2), ('izz', 0, 1)):
            inertia.find(tag).text = str(mass[0] * (radii[a] ** 2 + radii[b] ** 2) / 5)
        inertial.find('pose').text = f'0 0 {(berry.low[2] + berry.high[2]) * normalized_scale / 2} 0 0 0'

    ET.SubElement(link, 'pose').text = link_pose #POSE
    ET.SubElement(link, 'gravity').text = '1'
    ET.SubElement(link, 'self_collide').text = link_colide # COLLISIONS
    ET.SubElement(link, 'kinematic').text = '0'
    ET.SubElement(link, 'enable_wind').text = '0'
    visual = ET.SubElement(link, 'visual', name='visual')
    ET.SubElement(visual, 'pose').text = leaf_mesh_pose #'0 0 0 3.14159265 -1.570796 0'
    geometry = ET.SubElement(visual, 'geometry')
    mesh = ET.SubElement(geometry, 'mesh')
    ET.SubElement(mesh, 'uri').text = leaf_visual #VISUAL MESH
    ET.SubElement(mesh, 'scale').text = leaf_scale_visual_c #SCALE VISUAL
    ET.SubElement(visual, 'transparency').text = '0'
    ET.SubElement(visual, 'cast_shadows').text = '1'

    if factor >= 4:
        visual2 = ET.SubElement(link, 'visual', name='visual_2')
        if factor >= 5: 
            ET.SubElement(visual2, 'pose').text = '0 0 -0.004 0 3.141593 0'
        else:
            ET.SubElement(visual2, 'pose').text = '0 0 -0.000 0 3.141593 0'
        geometry_2 = ET.SubElement(visual2, 'geometry')
        mesh_2 = ET.SubElement(geometry_2, 'mesh')
        ET.SubElement(mesh_2, 'uri').text = calyx_mesh
        ET.SubElement(mesh_2, 'scale').text = scalecalyx
        ET.SubElement(visual2, 'transparency').text = '0'
        ET.SubElement(visual2, 'cast_shadows').text = '1'

    collision = ET.SubElement(link, 'collision', name='collision')
    ET.SubElement(collision, 'laser_retro').text = '0'
    ET.SubElement(collision, 'max_contacts').text = '10'
    ET.SubElement(collision, 'pose').text = leaf_mesh_pose #'0 0 0 3.14159265 -1.570796 0'
    geometry_col = ET.SubElement(collision, 'geometry')
    mesh_col = ET.SubElement(geometry_col, 'mesh')
    ET.SubElement(mesh_col, 'uri').text = leaf_visual #COLLISION MESH
    ET.SubElement(mesh_col, 'scale').text = leaf_scale_collision_c #SCALE COLLISION
    surface = ET.SubElement(collision, 'surface')
    friction = ET.SubElement(surface, 'friction')
    ode_friction = ET.SubElement(friction, 'ode')
    ET.SubElement(ode_friction, 'mu').text = '1'
    ET.SubElement(ode_friction, 'mu2').text = '1'
    ET.SubElement(ode_friction, 'fdir1').text = '0 0 0'
    ET.SubElement(ode_friction, 'slip1').text = '0'
    ET.SubElement(ode_friction, 'slip2').text = '0'
    torsional = ET.SubElement(friction, 'torsional')
    ET.SubElement(torsional, 'coefficient').text = '1'
    ET.SubElement(torsional, 'patch_radius').text = '0'
    ET.SubElement(torsional, 'surface_radius').text = '0'
    ET.SubElement(torsional, 'use_patch_radius').text = '1'
    torsional_ode = ET.SubElement(torsional, 'ode')
    ET.SubElement(torsional_ode, 'slip').text = '0'
    bounce = ET.SubElement(surface, 'bounce')
    ET.SubElement(bounce, 'restitution_coefficient').text = '0'
    ET.SubElement(bounce, 'threshold').text = '1e+06'
    contact = ET.SubElement(surface, 'contact')
    ET.SubElement(contact, 'collide_without_contact').text = '0'
    ET.SubElement(contact, 'collide_without_contact_bitmask').text = '1'
    ET.SubElement(contact, 'collide_bitmask').text = '1'
    contact_ode = ET.SubElement(contact, 'ode')
    ET.SubElement(contact_ode, 'soft_cfm').text = '0'
    ET.SubElement(contact_ode, 'soft_erp').text = '0.2'
    ET.SubElement(contact_ode, 'kp').text = '1e+13'
    ET.SubElement(contact_ode, 'kd').text = '1'
    ET.SubElement(contact_ode, 'max_vel').text = '0.01'
    ET.SubElement(contact_ode, 'min_depth').text = '0'
    contact_bullet = ET.SubElement(contact, 'bullet')
    ET.SubElement(contact_bullet, 'split_impulse').text = '1'
    ET.SubElement(contact_bullet, 'split_impulse_penetration_threshold').text = '-0.01'
    ET.SubElement(contact_bullet, 'soft_cfm').text = '0'
    ET.SubElement(contact_bullet, 'soft_erp').text = '0.2'
    ET.SubElement(contact_bullet, 'kp').text = '1e+13'
    ET.SubElement(contact_bullet, 'kd').text = '1'

    
    joint_parent = f"{names_terminal_flower[e]}"
    joint_child = f"{link_name}"
    joint_name = f"{link_name}_{joint_parent}"
    
    joint = ET.SubElement(model, 'joint', {'name': joint_name, 'type': 'universal'}) #NAME
    ET.SubElement(joint, 'parent').text = joint_parent #PARENT
    ET.SubElement(joint, 'child').text = joint_child #CHILD
    ET.SubElement(joint, 'pose').text = '0 0 -0.02 0 -0 0'
    axis = ET.SubElement(joint, 'axis')
    ET.SubElement(axis, 'xyz').text = '1 0 0'
    limit1 = ET.SubElement(axis, 'limit')
    ET.SubElement(limit1, 'lower').text = '-1.79769e+308'
    ET.SubElement(limit1, 'upper').text = '1.79769e+308'
    ET.SubElement(limit1, 'effort').text = '-1'
    ET.SubElement(limit1, 'velocity').text = '-1'
    dynamics1 = ET.SubElement(axis, 'dynamics')
    ET.SubElement(dynamics1, 'spring_reference').text = '0'
    ET.SubElement(dynamics1, 'spring_stiffness').text = leaf_stifness_c #STIFFNESS AXIS 1
    ET.SubElement(dynamics1, 'damping').text = leaf_damping_c #DAMPING AXIS 1
    ET.SubElement(dynamics1, 'friction').text = '0'
    axis2 = ET.SubElement(joint, 'axis2')
    ET.SubElement(axis2, 'xyz').text = '0 1 0'
    limit2 = ET.SubElement(axis2, 'limit')
    ET.SubElement(limit2, 'lower').text = '-1.79769e+308'
    ET.SubElement(limit2, 'upper').text = '1.79769e+308'
    ET.SubElement(limit2, 'effort').text = '-1'
    ET.SubElement(limit2, 'velocity').text = '-1'
    dynamics2 = ET.SubElement(axis2, 'dynamics')
    ET.SubElement(dynamics2, 'spring_reference').text = '0'
    ET.SubElement(dynamics2, 'spring_stiffness').text = leaf_stifness_c #STIFFNESS AXIS 1
    ET.SubElement(dynamics2, 'damping').text = leaf_damping_c #DAMPING AXIS 1
    ET.SubElement(dynamics2, 'friction').text = '0'
    physics = ET.SubElement(joint, 'physics')
    ode = ET.SubElement(physics, 'ode')
    ode_limit = ET.SubElement(ode, 'limit')
    ET.SubElement(ode_limit, 'cfm').text = '0'
    ET.SubElement(ode_limit, 'erp').text = '0.2'
    suspension = ET.SubElement(ode, 'suspension')
    ET.SubElement(suspension, 'cfm').text = '0'
    ET.SubElement(suspension, 'erp').text = '0.2'

rough_string = ET.tostring(sdf, encoding='utf-8')
reparsed = minidom.parseString(rough_string)
pretty_xml = reparsed.toprettyxml(indent="  ")
with open(path_sdf + '/model.sdf', 'w', encoding='utf-8') as f:
    f.write(pretty_xml)
config_content = f'''<?xml version="1.0" ?>
<model>
    <name>{case_name}</name>
    <version>1.0</version>
    <sdf version="1.7">model.sdf</sdf>
    <author>
        <name>Luis Herrera Ubaldo</name>
        <email>29851656@students.lincoln.ac.uk</email>
    </author>
    <description></description>
</model>
'''
config_path = os.path.join(path_sdf, 'model.config')
with open(config_path, 'w', encoding='utf-8') as f:
    f.write(config_content)
world_name = case_name + '_gz'
world_content = f'''<?xml version="1.0" ?>
<sdf version="1.7">
  <world name="{world_name}">
    <gravity>0 0 -9.8</gravity>
    <physics type="ode" name="default_physics">
        <max_step_size>0.001</max_step_size>
        <real_time_factor>1</real_time_factor>
        <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    {f'<plugin name="delayed_plant_self_collision" filename="libdelayed_plant_self_collision.so"><model_name>{case_name}</model_name><delay_seconds>{args.self_collision_delay}</delay_seconds></plugin>' if args.self_collision_delay > 0 else ''}
    <include>
      <uri>model://ground_plane</uri>
      <pose>0 0 0 0 0 0</pose>
    </include>
    <include>
      <uri>model://{case_name}</uri>
      <pose>0 0 0 0 0 0</pose>
    </include>
    <light type="directional" name="sun">
      <pose>0 0 10 0 0 0</pose>
      <diffuse>1 1 1 1</diffuse>
      <specular>1 1 1 1</specular>
      <attenuation>
        <range>1000</range>
        <constant>0</constant>
        <linear>0</linear>
        <quadratic>0</quadratic>
      </attenuation>
    </light>
  <state world_name="{world_name}">
    <sim_time>0 0</sim_time>
    <real_time>0 0</real_time>
    <wall_time>0 0</wall_time>
    <iterations>0</iterations>
    <paused>false</paused>
  </state>
  </world>
</sdf>
'''
world_file_name = f'{world_name}.world'
world_path = os.path.join(str(args.output_dir.resolve()), case_name, world_file_name)
with open(world_path, 'w', encoding='utf-8') as f:
    f.write(world_content)
world_name_ign = case_name + '_ign'
world_content_ignition = f'''<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="{world_name}">
    <gravity>0 0 -9.8</gravity>
    <physics name="default_physics" type="ode">
        <max_step_size>0.001</max_step_size>
        <real_time_factor>1</real_time_factor>
        <real_time_update_rate>1000</real_time_update_rate>
    </physics>

    <include>
      <uri>model://{case_name}</uri>
      <pose>0 0 0 0 0 0</pose>
    </include>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <attenuation>
        <range>1000</range>
        <constant>0.9</constant>
        <linear>0.01</linear>
        <quadratic>0.001</quadratic>
      </attenuation>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
          <material>
            <ambient>0.8 0.8 0.8 1</ambient>
            <diffuse>0.8 0.8 0.8 1</diffuse>
            <specular>0.8 0.8 0.8 1</specular>
          </material>
        </visual>
      </link>
    </model>
  </world>
</sdf>
'''
world_file_name_ignition = f'{world_name_ign}.sdf'
world_path_ignition = os.path.join(str(args.output_dir.resolve()), case_name, world_file_name_ignition)
with open(world_path_ignition, 'w', encoding='utf-8') as f:
    f.write(world_content_ignition)

print("\n")
print(f"export GAZEBO_MODEL_PATH={str(args.output_dir.resolve())}:$GAZEBO_MODEL_PATH")
classic_world = os.path.join(str(args.output_dir.resolve()), case_name, world_name + '.world')
if args.self_collision_delay > 0:
    print(f"{Path(ws_path).parent / 'run_simulation.sh'} --file {classic_world}\n")
else:
    print(f"gazebo {classic_world}\n")

model_path = str(args.output_dir.resolve())
print(f'export IGN_GAZEBO_RESOURCE_PATH="{model_path}${{IGN_GAZEBO_RESOURCE_PATH:+:$IGN_GAZEBO_RESOURCE_PATH}}"')
print(f"ign gazebo {os.path.join(str(args.output_dir.resolve()), case_name, world_name_ign)}.sdf\n")


