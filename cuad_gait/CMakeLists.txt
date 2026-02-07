cmake_minimum_required(VERSION 3.8)
project(cuad_gait)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

install(
  DIRECTORY 
  config
  launch
  DESTINATION
  share/${PROJECT_NAME}/
)
# install(FILES
#     script/py/datos.csv
#     DESTINATION share/${PROJECT_NAME}/data
# )


# install(
#   DIRECTORY 
#   script/py/
#   DESTINATION lib/${PROJECT_NAME}
#   USE_SOURCE_PERMISSIONS
# )


install(PROGRAMS
    script/py/cap5_01_marcha_empírica.py
    script/py/cap5_02_trote_cine_inver_direc_01.py
    script/py/cap5_02_trote_cine_inver_direc_02.py
    script/py/cap5_02_trote_cine_inver_direc_03.py
    script/py/cap5_02_trote_cine_inver_direc_03_1.py
    script/py/cap5_02_trote_cine_inver_direc_04.py
    script/py/cap5_02_trote_cine_inver_direc_05.py
    script/py/cap5_02_trote_cine_inver_direc_05_buena_marcha.py
    script/py/cap5_03_trayectoria.py
    script/py/cap5_03_trayectoria_2.py
    script/py/publicacion_tf_odom.py
    script/py/inicializando_pose.py
    script/py/velocidad_odom.py   
    script/py/velocidad_odom_2.py   
    script/py_2/trayectoria.py
    script/py/cap5_02_trote_01_rectificada.py
    script/py/posicion_inicial.py
    script/py/cap5_02_trote_03_rectificada_interpolada.py
    script/py/cap5_02_trote_02_cicloide.py
    script/py/cap5_02_trote_04_cicloide_interpolada.py
    script/py/cap5_03_giro_vuelta_izquierda.py
    script/py/cap5_03_giro_lateral.py
    script/py/caf_01.py
    script/py/caf_02.py    
    script/py/caf_03_00.py    
    script/py/caf_00.py
    script/py_2/marker_publisher.py
    script/py/caf_03_00_velocidad.py
    script/py/reset_ubic.py
    script/py/cuadrupedo/static_support_controller.py
    script/py/postura_inicial.py
    script/cpy/testeos/test_urdf_loader_node.py
    script/cpy/testeos/test_joint_command_publisher.py
    script/cpy/testeos/test_forward_kinematics_leg.py
    script/cpy/testeos/ik_test_node.py
    script/cpy/testeos/test_sim_time.py
    script/cpy/testeos/timers.py
    script/cpy/testeos/test_trot_node.py
    script/cpy/cuadrupedo/inicio_postura.py
    script/cpy/cuadrupedo/locomotion_node.py
    script/cpy/model/tunnint.py

    

    DESTINATION lib/${PROJECT_NAME}
    )


    # Instalar la carpeta cuadrupedo como módulo Python
install(
  DIRECTORY script/py/cuadrupedo
  DESTINATION lib/${PROJECT_NAME}/
)
install(
  DIRECTORY script/cpy/adaptar
  DESTINATION lib/${PROJECT_NAME}/
)

install(
  DIRECTORY script/cpy/model
  DESTINATION lib/${PROJECT_NAME}/
)

install(
  DIRECTORY script/cpy/control
  DESTINATION lib/${PROJECT_NAME}/
)
install(
  DIRECTORY script/cpy/visualizar
  DESTINATION lib/${PROJECT_NAME}/
)
install(
  DIRECTORY script/cpy/planning
  DESTINATION lib/${PROJECT_NAME}/
)
install(
  DIRECTORY script/cpy/cuadrupedo  
  DESTINATION lib/${PROJECT_NAME}/
)

ament_package()

