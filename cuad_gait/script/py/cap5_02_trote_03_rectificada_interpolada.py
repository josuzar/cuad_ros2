#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from xml.etree import ElementTree as ET
import subprocess
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import TransformStamped
import tf_transformations
from ament_index_python.packages import get_package_share_directory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import os
import yaml
from urdf_parser_py.urdf import URDF
import math
from collections import OrderedDict
import time
from marker_publisher import MarkerPublisher





        #Datos de inicialización
            # Longitud de extremidades 
            # Ángulos iniciales
            # Elementos del yaml
            # Puntos de trayectoria círcular(points_balanceo) directo(points_directo)
            #    Generar en un array: Trayectorias de Balanceo - Impulso, así como Impulso - Balanceo.  
            #           
            # Cargar los ángulos por cinemática inversa y generar las trayectorias con ángulos para enviar
            # cómo ángulos. 



        # Enviar con comando los ángulos.
        #   Se envía los ángulos cálculados en la inicialización en dos procesos. 
        #   Primero: 
        #       Envío de ángulos a las cuatro extremidades.
                        # Extremidad 01: Balanceo - Impulso 
                        # Extremidad 02: Impulso  - Balanceo
                        # Extremidad 03: Impulso  - Balanceo
                        # Extremidad 04: Balanceo - Impulso 

class QuadrupedController(Node):
    def __init__(self):


        super().__init__('Controlador_cuadrupedo_trayectoria')
        self.get_logger().info(f"se inicia el nodo quadruped_controller_trayectoria")
        self.publisher_trajectory = self.create_publisher( JointTrajectory, '/joint_group_effort_controller/joint_trajectory', 10)
        self.declare_parameter('dezplazamiento',0.0)
        self.declare_parameter('amplitud',0.0)

        self.legs_controllers=None
        self.Longitud_extremidades= {"l0": 0.0, "l1": 0.0, "l2": 0.0}  #l0, l1 y l2
        self.angulos_iniciales= {'alpha': 0.0, 'theta': 0.0}

        self.angulos_balanceo_impulso=[]   #Serán 10 array cada uno de 3 elementos. 
        self.angulos_impulso_balanceo=[]   #Serán 10 array cada uno de 3 elementos.
       # Vamos a usar self.legs_controllers['ade_iz'] para poder llamar a cada uno de los datos iniciales.


        # Inicializar subsistemas
        self.tf_manager = TFManager(self)
        self.marker_publisher = MarkerPublisher()
        # Cargar archivo yaml
        self.link_yaml= self._load_configuration_yaml()
        self.link_base=self.link_yaml['base']

             
        self.puntos = [ ]              # es lo que tiene que generar la trayectoria
        self.angulos_deseados_balanceo = [ ]
        self.angulos_deseados_impulso = [ ]
               
        # inicializando el buffer para la función lookup_transform
        self.timer1 = self.create_timer(0.5, self.inicializando_todo)  

      

    #############################
    ########## Métodos ##########
    #############################

    def inicializando_todo(self):
        self.get_logger().info(f" Iniciando la función lookup_transform ")
        if  self.tf_manager.tf_buffer.can_transform(self.link_base, self.link_yaml['ade_iz'][0], rclpy.time.Time()) :
           # Usar el tiempo actual para la consulta
            self.get_logger().info(f" se ha inicializado la función lookup_transform")
            self.timer1.cancel()
            self.legs_controllers=self.inicializar_extremidades()
            self.timer3 = self.create_timer(0.25, self.establecer_trayectoria)  

            self.timer2 = self.create_timer(0.5, self.enviar_trayectoria_callback)  
            
            # Habilita los puntos para ver la trayectoria
            # self.timer_trayectoria = self.create_timer(0.01, self.publish_markers)
            


        else :
           self.get_logger().info(f"Aún no se puede iniciar la función lookup_transofrm")



    def inicializar_extremidades(self):
        """Carga configuración e inicializa las piernas"""
        legs=[]
        legs = OrderedDict()
        
        for leg_name, links in self.link_yaml.items():
            if leg_name == 'base':
                continue
            #    Se inicializa cada pierna se ingresa:
            #     * leg_name: nombre de la pierna;
            #     * links: [cadera, antebrazo, brazo] 
            #     * tf_manager: referencia que copia la dirección del buffer  
           
              
            controller = LegController(leg_name,self.link_base, links, self.tf_manager)  #Iniciamos el controllador de cada pie
            try:
                controller.initialize(links)    # Iniciar el controladore
                legs[leg_name] = controller
                # print(links)
                self.get_logger().info(f"Pierna {leg_name} inicializada {links} ")
                # self.get_logger().info(f"Veamos la pierna {legs[leg_name].lengths['l0']} ")
            except Exception as e:
                self.get_logger().error(f"Error inicializando {leg_name}: {str(e)}")


        self.Longitud_extremidades=legs['ade_iz'].lengths
        self.angulos_iniciales=legs['ade_iz'].initial_angles
        print("Se ha impreso el ángulo: ",self.angulos_iniciales["theta"])
        return legs    



        dezp=self.get_parameter('dezplazamiento').get_parameter_value().double_value
        amplitu=self.get_parameter('amplitud').get_parameter_value().double_value
        print(amplitu)


    def establecer_trayectoria(self):
        # Se obtiene la posición actual del pie de la pierna trasera izquierda ("back_iz")
        x_pie = self.legs_controllers["back_iz"].transforms['pie'].transform.translation.x
        y_pie = self.legs_controllers["back_iz"].transforms['pie'].transform.translation.y
        z_pie = self.legs_controllers["back_iz"].transforms['pie'].transform.translation.z

        print("posicion del pie", z_pie)

        # Radio utilizado para definir el tamaño del punto en la visualización
        radio = 0.005


        # Listas para almacenar los ángulos calculados
        angulo_balanceo = []
        angulo_impulso = []

        # Limpia listas internas del objeto antes de reutilizarlas
        self.puntos.clear()
        self.angulos_deseados_balanceo.clear()

        # Obtención de parámetros definidos por el usuario desde ROS 2
        dezp = self.get_parameter('dezplazamiento').get_parameter_value().double_value
        amplitu = self.get_parameter('amplitud').get_parameter_value().double_value

        print(dezp)

        # Generación de 11 puntos para la fase de balanceo
        for i in range(11):
            x_pie_ = x_pie
            y_pie_ = dezp * 2 * (math.cos(math.pi * (10 - i) / 10)) + y_pie
            z_pie_ = amplitu * abs(math.sin(math.pi * (10 - i) / 10)) + z_pie
            punto = (x_pie_, y_pie_, z_pie_, radio)
            punto_deseado = Punto(x_pie_, y_pie_, z_pie_)
            self.puntos.append(punto)

            print(punto_deseado.z)

            # Cálculo de ángulos articulares para alcanzar el punto deseado (cinemática inversa)
            angulo_actuales = KinematicUtils.calculate_angle_beta_theta(
                self.legs_controllers["back_iz"],
                punto_deseado,
                self.Longitud_extremidades,
                self.angulos_iniciales
            )
            angulo_balanceo.append(angulo_actuales)

        # Generación de 11 puntos para la fase de impulso (sin elevación en z)
        for i in range(11):
            x_pie_ = x_pie
            y_pie_ = dezp * (math.cos(math.pi * (i) / 10)) + y_pie
            z_pie_ = 0 * amplitu * abs(math.sin(math.pi * (i) / 10)) + z_pie
            punto = (x_pie_, y_pie_, z_pie_, radio)
            punto_deseado = Punto(x_pie_, y_pie_, z_pie_)
            self.puntos.append(punto)

            # Cálculo de ángulos articulares para la fase de impulso
            angulo_actuales = KinematicUtils.calculate_angle_beta_theta(
                self.legs_controllers["back_iz"],
                punto_deseado,
                self.Longitud_extremidades,
                self.angulos_iniciales
            )
            angulo_impulso.append(angulo_actuales)

        # Se concatenan las trayectorias de ambas fases
        angulo_balanceo = angulo_balanceo + angulo_impulso
        angulo_impulso = angulo_impulso + angulo_balanceo

        # Se suman los ángulos de ambas fases y se guardan como trayectoria deseada
        for b, i in zip(angulo_balanceo, angulo_impulso):
            self.angulos_deseados_balanceo.append(b + i)

        print(self.angulos_deseados_balanceo)


    def enviar_trayectoria_callback(self):
        self.enviar_trayectoria(total_time=0.5)

            
    def enviar_trayectoria(self, total_time):


        trajectory = JointTrajectory()
        trajectory.joint_names = [
            'torso_cadera_back_iz', 'cadera_antebrazo_back_iz', 'antebrazo_brazo_back_iz',
            'torso_cadera_back_de', 'cadera_antebrazo_back_de', 'antebrazo_brazo_back_de',
            'torso_cadera_ade_iz', 'cadera_antebrazo_ade_iz', 'antebrazo_brazo_ade_iz',
            'torso_cadera_ade_de', 'cadera_antebrazo_ade_de', 'antebrazo_brazo_ade_de'
        ]

        intervalo_tiempo = total_time / len(self.angulos_deseados_balanceo)

        for i, (alph_balanceo, theta_balanceo, alpha_impulso, theta_impulso) in enumerate(self.angulos_deseados_balanceo):
            point = JointTrajectoryPoint()
            posiciones = [
                0.0, alph_balanceo, theta_balanceo,   # back_iz
                0.0, alpha_impulso, theta_impulso,    # back_de
                0.0, alpha_impulso, theta_impulso,    # ade_iz
                0.0, alph_balanceo, theta_balanceo    # ade_de
            ]
            point.positions = posiciones

            tiempo_actual = intervalo_tiempo * (i + 1)
            point.time_from_start.sec = int(tiempo_actual)
            point.time_from_start.nanosec = int((tiempo_actual % 1) * 1e9)

            trajectory.points.append(point)

        self.publisher_trajectory.publish(trajectory)
        self.get_logger().info('Trayectoria enviada correctamente.')
    

                
            
             

    def publish_markers(self):
        for i, (x, y, z, radius) in enumerate(self.puntos):
            self.marker_publisher.publish_marker(x, y, z, radius, i)
        


    def _load_configuration_yaml(self):
        """Carga la configuración desde YAML
           Devuelve:
            { base: base_link;
                back_iz: {cadera_back_iz,antebrazo_back_iz,brazo_back_iz,brazo_back_iz_final} ;
                back_de: {cadera_back_de,antebrazo_back_de,brazo_back_de,brazo_back_de_final} ;
                ade_de: {cadera_ade_de,antebrazo_ade_de,brazo_ade_de,brazo_ade_de_final } ;
                ade_iz: {cadera_ade_iz,antebrazo_ade_iz,brazo_ade_iz,brazo_ade_iz_final }
            }
        """
        package_name = "cuad_gait"
        config_path = os.path.join(
            get_package_share_directory(package_name),
            "config",
            "links_maps.yaml"
        )
        
        try:
            with open(config_path, 'r') as f:
                return yaml.safe_load(f)['ros_parameters']['links_map']
        except Exception as e:
            self.get_logger().error(f"Error cargando configuración: {str(e)}")
            rclpy.shutdown()



################################################
################################################
################################################
######### Clases para el funcionamiento ########
################################################
################################################
################################################


# ---------------------------
# Módulo: TF Manager
# ---------------------------
class TFManager:
    """Maneja todas las transformaciones de coordenadas"""
    
    def __init__(self, node):
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)


    def get_transform(self, source, target):

        try:
            return self.tf_buffer.lookup_transform(source, target, rclpy.time.Time())
        except Exception as e:
            print("No exito ")
            raise RuntimeError(f"Transform error {source} to {target}: {str(e)}")

    
# ---------------------------
# Módulo: Leg Controller
# ---------------------------

class LegController:
    """Controlador individual para cada pierna del robot"""
    
    __slots__ = ['name', 'links', 'tf_manager', 'lengths', 'initial_angles', 'initial_angles_acutalizado', 'initial_position', 'base_link_controller','transforms' ]

    def __init__(self, leg_name, base_link, links, tf_manager):
        self.name = leg_name
        self.links = links
        self.base_link_controller = base_link
        self.tf_manager = tf_manager
        self.lengths = {'l0': 0.0, 'l1': 0.0, 'l2': 0.0}
        self.initial_angles = {'alpha': 0.0, 'theta': 0.0}
        self.initial_angles_acutalizado = {'alpha': 0.0, 'theta': 0.0}
        self.initial_position = {'y': 0.0, 'z': 0.0}
        self.transforms=None
        
    def initialize(self,links):
        """
            Apuntamos a todos los puntos desde la base
            Vector: desde la base a el origen de cada extremidad
            Se genera una variable Array llamada transforms que 
            guar todas estos puntos
        """
        self.transforms = self._get_initial_transforms(links) 
        self._calculate_kinematic_parameters(self.transforms ) 

    def _get_initial_transforms(self, links):
        return {
                'cadera': self.tf_manager.get_transform(self.base_link_controller, links[0]),
                'antebrazo': self.tf_manager.get_transform(self.base_link_controller, links[1]),
                'brazo': self.tf_manager.get_transform(self.base_link_controller, links[2]),
                'pie': self.tf_manager.get_transform(self.base_link_controller, links[3])
            }

    
    def _calculate_kinematic_parameters(self, transforms):
        # Cálculo de longitudes
        points = {k: v.transform.translation for k, v in transforms.items()}


        self.lengths['l0'] = KinematicUtils.calculate_distance(points['cadera'], points['antebrazo'])
        self.lengths['l1'] = KinematicUtils.calculate_distance(points['antebrazo'], points['brazo'])
        self.lengths['l2'] = KinematicUtils.calculate_distance(points['brazo'], points['pie'])
        
        # Cálculo de ángulos iniciales
        self.initial_angles['alpha'] = math.pi - KinematicUtils.calculate_angle(
            points['cadera'], points['antebrazo'], points['brazo'],
            self.lengths['l0'], self.lengths['l1']
        )
        
        self.initial_angles['theta'] = math.pi - KinematicUtils.calculate_angle(
            points['antebrazo'], points['brazo'], points['pie'],
            self.lengths['l1'], self.lengths['l2']
        )
        print("tetha el origintal: ", self.initial_angles['theta'])
        
        # Guardar posición inicial
        self.initial_position = {
            'y': points['pie'].y,
            'z': points['pie'].z
        }
    

# ---------------------------
# Módulo: Kinematic Utilities
# ---------------------------
class KinematicUtils:
    """Clase estática con funciones matemáticas para cálculos cinemáticos"""
    
    @staticmethod
    def calculate_distance(p1, p2):
        return math.sqrt((p1.y - p2.y)**2 + (p1.z - p2.z)**2)

    @staticmethod
    def calculate_angle(a, b, c, la, lb):
        dot_product = (b.y - a.y)*(c.y - b.y) + (b.z - a.z)*(c.z - b.z)
        return math.acos(dot_product / (la * lb))
   
    @staticmethod  # dejaremos esto por acá.
    def calculate_angle_beta(a, b, c, la, lb):
        dot_product = (b.y - a.y)*(c.y - b.y) + (b.z - a.z)*(c.z - b.z)
        return math.acos(dot_product / (la * lb))
    
    @staticmethod
    def angulos_ley_cosenos(l1,l2,l3):
        return math.acos(  (l1 ** 2+ l2 ** 2 - l3 **2  )/(2*l1*l2))

    @staticmethod
    def calculate_angle_beta_theta(extremidad_inicial, punto_deseado, longitud_extremidades,angulos_iniciales):
        
        la=longitud_extremidades["l1"]
        lb=longitud_extremidades["l2"]
        alpha_inicial=angulos_iniciales["alpha"]
        theta_inicial=angulos_iniciales["theta"]

        punto_antebrazo=extremidad_inicial.transforms['antebrazo'].transform.translation
        punto_brazo=extremidad_inicial.transforms['brazo'].transform.translation
        l3n=KinematicUtils.calculate_distance(punto_antebrazo,punto_deseado)
        l3n_l1=KinematicUtils.calculate_distance(punto_brazo,punto_deseado)
        theta_actual=KinematicUtils.angulos_ley_cosenos(la,lb,l3n)
        gamma_actual=KinematicUtils.angulos_ley_cosenos(la,l3n,lb)
        betha_actual=KinematicUtils.angulos_ley_cosenos(la,l3n,l3n_l1)
        #comandos para enviar.-
        # theta_inicial=theta_inicial   # 1.16340
        # alpha_inicial=0.0    # 0.2   
        theta_inicial=1.16340
        alpha_inicial= 0.2  
        theta_actual=theta_inicial-theta_actual
        print("theta comando:", theta_actual)
        alpha_actual=betha_actual-gamma_actual+alpha_inicial
        print("alpha comanbdo:", theta_actual)

        # print(" Alpha: ",alpha_actual, "Theta: ", theta_actual)
        
        return  alpha_actual, theta_actual

    @staticmethod
    def quaternion_to_euler(quaternion):
        roll, pitch, yaw = tf_transformations.euler_from_quaternion([
            quaternion.x, quaternion.y, quaternion.z, quaternion.w
        ])
        return roll, pitch, yaw 

class Punto:
    def __init__(self, x, y, z):
        self.x = x
        self.y = y
        self.z = z



def main():
    rclpy.init()
    controller = QuadrupedController()
    try:
        rclpy.spin(controller)

    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

   



# def main():
#     rclpy.init()
#     controller = QuadrupedController()
#     try:
#         rclpy.spin(controller)

#     except KeyboardInterrupt:
#         pass
#     finally:
#         controller.destroy_node()
#         rclpy.shutdown()

# if __name__ == '__main__':
#     main()