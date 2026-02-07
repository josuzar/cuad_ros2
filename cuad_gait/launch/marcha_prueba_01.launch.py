#!/usr/bin/env python3
# gait_control.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Obtiene la ruta de este paquete
    pkg_share = get_package_share_directory('cuad_gait')
    
    # Rutas a archivos de config
    gait_params_file = os.path.join(pkg_share, 'config', 'gait_parameters.yaml')
    posture_params_file = os.path.join(pkg_share, 'config', 'posture_control.yaml')
    
    # Nodo principal de control
    main_gait_control_node = Node(
        package='cuad_gait',
        executable='robot_marcha.py',  # Uno de los scripts
        name='robot_marcha',
        output='screen',
        # parameters=[gait_params_file, posture_params_file]
    )
    
    return LaunchDescription([
        main_gait_control_node
    ])