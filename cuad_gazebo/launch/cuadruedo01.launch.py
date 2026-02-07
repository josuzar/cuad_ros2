import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from ament_index_python.packages import get_package_prefix
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import DeclareLaunchArgument

def generate_launch_description():

    ####### DATA INPUT ##########
   # urdf_file = 'robot.xacro'
    urdf_file = 'descripcion_robot.urdf.xacro'
    package_description = "cuad_description"
    package_gazebo="cuad_gazebo"
    ####### DATA INPUT END ##########
    
    # Set the path to the WORLD model files. Is to find the models inside the models folder in my_box_bot_gazebo package
    robot_cuad_gazebo = get_package_share_directory(package_gazebo)

    print("Fetching URDF ==>")
    robot_desc_path = os.path.join(get_package_share_directory(package_description), "description/urdf", urdf_file)

    # Nodo para manejacolconr la descripción del robot y publicar las transformaciones (TF)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        emulate_tty=True,
        parameters=[{'robot_description': Command(['xacro ', robot_desc_path])}],
        output="screen"
    )

    # configuraremos todo para gazebo
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    install_dir = get_package_prefix(package_description)
    

    if 'GAZEBO_MODEL_PATH' in os.environ:
        os.environ['GAZEBO_MODEL_PATH'] =  os.environ['GAZEBO_MODEL_PATH'] + ':' + install_dir + '/share'
    else:
        os.environ['GAZEBO_MODEL_PATH'] =  install_dir + "/share"


    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py'),
        )
    )    

    # Position and orientation
    # [X, Y, Z]
    position = [0.0, 0.0, 0.1]
    # [Roll, Pitch, Yaw]
    orientation = [0.0, 0.0, 0.0]
    # Base Name or robot
    entity_name="robot_cuadrupedo"

    # Spawn ROBOT Set Gazebo
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_entity',
        output='screen',
        arguments=['-entity', entity_name,
                   '-x',str(position[0]), 
                   '-y', str(position[1]), 
                   '-z', str(position[2]),
                   '-R', str(orientation[0]), 
                   '-P', str(orientation[1]), 
                   '-Y', str(orientation[2]),
                   '-topic', '/robot_description'
                   ]
    )


    # una vez ya esté el robot cargado podremos llamar a los controladores, tener en cuenta que esto se hace desde que gazebo
    # ha cargado el control mananger a traves del urdf y las configuraciones de plugin ros2_control y hardware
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



    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster",
                   "--controller-manager", "/controller_manager"],
    )

    robot_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_group_effort_controller", "-c", "/controller_manager"],
    )


    # Crear y retornar la descripción de lanzamiento
    return LaunchDescription(
        [
            DeclareLaunchArgument(
            'world',
            default_value=[os.path.join(robot_cuad_gazebo, 'worlds', 'default.world'), ''],
            description='SDF world file'),
            robot_state_publisher,
            rviz_node,
            gazebo,
            spawn_robot,
            joint_state_broadcaster_spawner,
            robot_controller_spawner
        ]
    )
