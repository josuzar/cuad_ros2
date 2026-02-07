import os
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command
from ament_index_python.packages import get_package_prefix
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution
from launch.event_handlers import OnProcessExit
from launch.actions import RegisterEventHandler, TimerAction



def generate_launch_description():

    ####### Nombre de archivo del robot ##########
    urdf_file = 'descripcion_robot.urdf.xacro'
    ####### Nombre de los paquetes ##########
    package_description = "cuad_description"
    package_gazebo="cuad_gazebo"
      
    ####### Ruta de paquetes del robot y de Gazeb (Mundo) ##########
    gazebo_pack_share =  launch_ros.substitutions.FindPackageShare(package=package_gazebo).find(package_gazebo)
    descri_pack_share = launch_ros.substitutions.FindPackageShare(package=package_description).find(package_description)
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    install_dir_description = get_package_prefix(package_description)  #Encontrar la ruta share donde están las librerías .so
    rviz_config_dir = os.path.join(get_package_share_directory(package_description), 'description/config/rviz2/', 'configuracion_rviz2.rviz')
    

    ####### Ruta del robot para colocarlo en el tópico /robot_description
    robot_desc_path = os.path.join(descri_pack_share, "description/urdf", urdf_file)

    #######Declaración de Parametros se ingresan por cmd o desde otro script #########
    declare_nombre_robot = DeclareLaunchArgument("nombre_robot", default_value="Cuad_dog")
    declare_use_sim_time = DeclareLaunchArgument("use_sim_time", default_value="True")

    declare_world_x = DeclareLaunchArgument("world_x", default_value="0.0")
    declare_world_y = DeclareLaunchArgument("world_y", default_value="0.0")
    declare_world_z = DeclareLaunchArgument("world_z", default_value="0.2")
    declare_gazebo_world = DeclareLaunchArgument( "world", default_value=os.path.join(gazebo_pack_share, "worlds/default_mio.world"))

    ###### Atrapar los parámetros declarados #####
    nombre_robot = LaunchConfiguration("nombre_robot")
    use_sim_time= LaunchConfiguration("use_sim_time")
    world_x = LaunchConfiguration("world_x")
    world_y = LaunchConfiguration("world_y")
    world_z = LaunchConfiguration("world_z")


    ### Publica la descripción del robot y publicar las transformaciones (TF)
    ### Previamente este nodo debe de recibir del tópico join_states los estados de las uniones 
    ### Así este nodo toma estos valores y los transforma en vectores de posición y rotación.
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        emulate_tty=True,
        parameters=[{'robot_description': Command(['xacro ', robot_desc_path])},
                     {'use_sim_time': use_sim_time}],
        output="screen"
    )

    #### Estableciendo las rutas donde gazebo debe de buscar las mallas y modelos del robot.
    #### En este caso deb e de buscarlo dentro del directorio de instalación de la descripción del robot.
    #### Si no se coloca esto entonces Gazebo no sabrá donde buscar y arroje un robot si cuerpo pero con alma jejeje.
    if 'GAZEBO_MODEL_PATH' in os.environ:
        os.environ['GAZEBO_MODEL_PATH'] =  os.environ['GAZEBO_MODEL_PATH'] + ':' + install_dir_description + '/share'
    else:
        os.environ['GAZEBO_MODEL_PATH'] =  install_dir_description + "/share"




    params_path = PathJoinSubstitution([
        FindPackageShare("cuad_gazebo"),
        "config",
        "gazebo_clock_params.yml"
    ])



    ### Aca lanzamos ya gazebo desde ros2 no desde la forma manual
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py'),
        ),
        launch_arguments={"world": LaunchConfiguration("world"),
                          'params_file': params_path}.items(),
    )

    # [Roll, Pitch, Yaw]
    orientation = [0.0, 0.0, 0.0]
    # Spawn ROBOT Set Gazebo
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_entity',
        output='screen',
        arguments=['-entity', nombre_robot,
                   '-x', world_x, 
                   '-y', world_y, 
                   '-z', world_z,
                   '-R', str(orientation[0]), 
                   '-P', str(orientation[1]), 
                   '-Y', str(orientation[2]),
                   '-topic', '/robot_description'
                   ]
    )


    # Configuración de RViz para visualizar el robot
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        name='rviz_node',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-d', rviz_config_dir]
    )


    # una vez ya esté el robot cargado podremos llamar a los controladores, tener en cuenta que esto se hace desde que gazebo
    # ha cargado el control mananger a traves del urdf y las configuraciones de plugin ros2_control y hardware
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
    
 # =======================================================================
    # ### NUEVO: AQUÍ ESTÁ LA PIEZA QUE FALTABA ###
    # Spawner para los sensores de Fuerza/Torque
 # === SPAWNERS PARA LOS 4 SENSORES FT ===
    ft_spawner_back_iz = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["ft_broadcaster_back_iz", "-c", "/controller_manager"],
    )
    
    ft_spawner_back_de = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["ft_broadcaster_back_de", "-c", "/controller_manager"],
    )
    
    ft_spawner_ade_iz = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["ft_broadcaster_ade_iz", "-c", "/controller_manager"],
    )
    
    ft_spawner_ade_de = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["ft_broadcaster_ade_de", "-c", "/controller_manager"],
    )
    # =======================================
    # =======================================================================   

    joint_effort_test_controller_spawner = Node(
    package="controller_manager",
    executable="spawner",
    arguments=["joint_effort_test_controller", "-c", "/controller_manager"],
    )
    publicacion_tf_odom_node = Node(
        package='cuad_gait',  # Asegúrate de que el archivo esté aquí
        executable='publicacion_tf_odom.py',  # Usa el nombre tal cual si no hay entrypoint
        name='publicacion_tf_odom',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    Inicializa_pose=Node(
    package='cuad_gait',
    executable='inicializando_pose.py',
    name='inicializando_pose',
    output='screen'
)
    
    inicializa_pose_event = RegisterEventHandler(
    OnProcessExit(
        target_action=robot_controller_spawner,
        on_exit=[TimerAction(period=2.0, actions=[Inicializa_pose])]
    )
)
    

    event_handler = RegisterEventHandler(
    event_handler=OnProcessExit(
        target_action=spawn_robot,
        on_exit=[joint_state_broadcaster_spawner]
    )
)
    # Crear y retornar la descripción de lanzamiento
    return LaunchDescription(
        [declare_nombre_robot,
         declare_gazebo_world,
         declare_use_sim_time,
         declare_world_x,
         declare_world_y,
         declare_world_z,
         robot_state_publisher,
         gazebo,
         publicacion_tf_odom_node,
         rviz_node,
         spawn_robot,
         joint_state_broadcaster_spawner,
         robot_controller_spawner, # este es el original
        #  ft_spawner_back_iz,
        #  ft_spawner_back_de,
        #  ft_spawner_ade_iz,
        #  ft_spawner_ade_de,
         #joint_effort_test_controller_spawner  # este es una prueba
         inicializa_pose_event
        ]
    )
