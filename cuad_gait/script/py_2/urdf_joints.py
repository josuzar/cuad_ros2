#!/usr/bin/env python3
import os
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
import numpy as np

package_name = "cuad_description"
urdf_filename = "descripcion_robot.urdf"

# Ruta completa al URDF dentro del paquete (asumo que está en cuad_gait/urdf/)
urdf_path = os.path.join(get_package_share_directory(package_name), "description/urdf", urdf_filename)
# Leer archivo URDF
tree = ET.parse(urdf_path)
root = tree.getroot()

# Lista para almacenar información
joints = []

# Iterar sobre cada joint
for joint in root.findall('joint'):
    joint_name = joint.get('name')
    parent = joint.find('parent').get('link')
    child = joint.find('child').get('link')
    
    # Extraer 'origin'
    origin = joint.find('origin')
    if origin is not None:
        xyz = origin.get('xyz', '0 0 0').split()
        rpy = origin.get('rpy', '0 0 0').split()
        xyz = [float(x) for x in xyz]
        rpy = [float(r) for r in rpy]
    else:
        xyz = [0.0, 0.0, 0.0]
        rpy = [0.0, 0.0, 0.0]
    
    joints.append({
        'joint_name': joint_name,
        'parent': parent,
        'child': child,
        'xyz': xyz,
        'rpy': rpy
    })



# Diccionario para ordenar los joints por extremidad
joints_xyz = {
    0: [],  # Base inercia
    1: [],  # Trasera izquierda
    2: [],  # Trasera derecha
    3: [],  # Delantera derecha
    4: [],  # Delantera izquierda
}

# Mapeo nombres-extremidad
extremidad_map = {
    'joint_base_torso': 0, 
    'joint_base_inercia': 0,
    'torso_cadera_back_iz': 1,
    'cadera_antebrazo_back_iz': 1,
    'antebrazo_brazo_back_iz': 1,
    'brazo_back_iz_final_joint': 1,
    'torso_cadera_back_de': 2,
    'cadera_antebrazo_back_de': 2,
    'antebrazo_brazo_back_de': 2,
    'brazo_back_de_final_joint': 2,
    'torso_cadera_ade_de': 3,
    'cadera_antebrazo_ade_de': 3,
    'antebrazo_brazo_ade_de': 3,
    'brazo_ade_de_final_joint': 3,
    'torso_cadera_ade_iz': 4,
    'cadera_antebrazo_ade_iz': 4,
    'antebrazo_brazo_ade_iz': 4,
    'brazo_ade_iz_final_joint': 4,
}



# Guardar la data extraída previamente
for joint in joints:
    extremidad = extremidad_map[joint['joint_name']]
    joints_xyz[extremidad].append(joint['xyz'])

# Convertir listas a numpy arrays
print("los joints")
print(joints_xyz)
for ext in joints_xyz:
    joints_xyz[ext] = np.array(joints_xyz[ext])
print("Cada uno de sus resultados")

print(joints_xyz[1][0])  # --> [X, Y, Z]
print(joints_xyz[1][1])  # --> [X, Y, Z]
print(joints_xyz[1][2])  # --> [X, Y, Z]
print(joints_xyz[1][3])  # --> [X, Y, Z]





# # Mostrar resultados
# for joint in joints:
#     print(f"Joint: {joint['joint_name']}")
#     print(f"  Parent link: {joint['parent']}")
#     print(f"  Child link: {joint['child']}")
#     print(f"  XYZ: {joint['xyz']}")
#     print(f"  RPY: {joint['rpy']}")
#     print('-----------------------------')
