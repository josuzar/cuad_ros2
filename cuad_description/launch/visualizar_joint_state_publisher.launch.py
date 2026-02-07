import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import TimerAction, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.substitutions import Command
from launch_ros.actions import Node

def generate_launch_description():

    ####### DATA INPUT ##########
    urdf_file = 'descripcion_robot.urdf.xacro'
    package_description = "cuad_description"
    ####### DATA INPUT END ##########

    print("Fetching URDF ==>")
    robot_desc_path = os.path.join(get_package_share_directory(package_description), "description/urdf", urdf_file)

    # Nodo para manejar la descripción del robot y publicar las transformaciones (TF)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        emulate_tty=True,
        parameters=[{'robot_description': Command(['xacro ', robot_desc_path])}],
        output="screen"
    )

    joint_state_publisher_nodo = Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_nodo',
            output='screen'
    )


    # Configuración de RViz para visualizar el robot
    rviz_config_dir = os.path.join(get_package_share_directory(package_description), 'description/config', 'rviz.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        name='rviz_node',
        parameters=[{'use_sim_time': True}],
        arguments=['-d', rviz_config_dir]
    )


    # Crear y retornar la descripción de lanzamiento
    return LaunchDescription(
        [
            robot_state_publisher,
            joint_state_publisher_nodo,
            rviz_node
        ]
    )
