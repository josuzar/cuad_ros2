#!/usr/bin/env python3
import os
import xml.etree.ElementTree as ET
import numpy as np
import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from ament_index_python.packages import get_package_share_directory
from marker_publisher import MarkerPublisher
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint



class DirectKinematicsNode(Node):
    def __init__(self):

        super().__init__('direct_kinematics_node')
        self.declare_parameter('amplitud', 0.05)
        self.declare_parameter('balanceo', 0.25)
        self.declare_parameter('retardo', 0.0)
        self.declare_parameter('fase_reta', 0.0)
        self.declare_parameter('dezplazamiento', 0.00)
        self.declare_parameter('giro', 0.0)
        self.declare_parameter('b_abertura',0.0)
        self.declare_parameter('c_atras',1.0)
        self.declare_parameter('cd',1.0)
        self.declare_parameter('ci',1.0)
        self.declare_parameter('altura',0.0)



        # self.declare_parameter('amplitud', 0.08)
        # self.declare_parameter('balanceo', 0.25)
        # self.declare_parameter('retardo', 0.15)
        # self.declare_parameter('fase_reta', 0.0)
        # self.declare_parameter('dezplazamiento', 0.05)

        
        self.publisher_ = self.create_publisher(
            JointTrajectory,
            '/joint_group_effort_controller/joint_trajectory',
            10
        )
        self.joint_names = [
            'torso_cadera_back_iz', 'cadera_antebrazo_back_iz', 'antebrazo_brazo_back_iz', 
            'torso_cadera_back_de', 'cadera_antebrazo_back_de', 'antebrazo_brazo_back_de', 
            'torso_cadera_ade_iz', 'cadera_antebrazo_ade_iz', 'antebrazo_brazo_ade_iz', 
            'torso_cadera_ade_de', 'cadera_antebrazo_ade_de', 'antebrazo_brazo_ade_de'
        ]
        self.legs_joints = {
            'back_iz': ['torso_cadera_back_iz', 'cadera_antebrazo_back_iz', 'antebrazo_brazo_back_iz', 'brazo_back_iz_final_joint'],
            'back_de': ['torso_cadera_back_de', 'cadera_antebrazo_back_de', 'antebrazo_brazo_back_de', 'brazo_back_de_final_joint'],
            'ade_iz':  ['torso_cadera_ade_iz', 'cadera_antebrazo_ade_iz', 'antebrazo_brazo_ade_iz', 'brazo_ade_iz_final_joint'],
            'ade_de':  ['torso_cadera_ade_de', 'cadera_antebrazo_ade_de', 'antebrazo_brazo_ade_de', 'brazo_ade_de_final_joint'],
        }

        self.joint_origins_inicial = self.load_joint_origins()   # Vectores por cada articulación.
        print("load_joints",self.load_joint_origins())
        self.offset_y_long=self.compute_link_offsets()            # offset de cada articulación del antebrazo y brazo por cada pie
        print("Mis ángulos ",self.offset_y_long)

        # Diccionarios para almacenar resultados
        self.angles = {}      # θ1, θ2, θ3
        self.positions = {}   # pos_mid, pos_next, pos_foot
        self.D_tarjet = {}  # Inicialización del objetivo del 
        self.D_tarjet_move = None  # ✅ correcto
        self.D_tarjet_fijo_foto=None
        self.iterar=0

        self.marker_publisher = MarkerPublisher()

        self.create_subscription(JointState, '/joint_states', self.joint_states_callback, 10)
        self.variacion_tiempo_1=0.005
        self.variacion_tiempo_2=0.003


        self.create_timer(self.variacion_tiempo_1, self.angulos_theta)
        self.create_timer(self.variacion_tiempo_2, self.update_trajectory)
        self.y_balanceo = 0.0
        self.z_balanceo=0.0
        self.y_impulso = 0.0
        self.z_impulso =0.0




    def load_joint_origins(self):
        package_name = "cuad_description"
        urdf_filename = "descripcion_robot.urdf"
        urdf_path = os.path.join(get_package_share_directory(package_name), "description/urdf", urdf_filename)

        tree = ET.parse(urdf_path)
        root = tree.getroot()

        joints = {}
        for joint in root.findall('joint'):
            joint_name = joint.get('name')
            xyz_str = joint.find('origin').get('xyz', '0 0 0')
            joints[joint_name] = np.array([float(val) for val in xyz_str.split()])
        return joints
    
    def compute_link_offsets(self):
        offsets_longitudes={}
        for leg, joints in self.legs_joints.items():
             offset_1=math.atan(self.joint_origins_inicial[joints[2]][2]/self.joint_origins_inicial[joints[2]][1])
             offset_2=math.atan(self.joint_origins_inicial[joints[3]][2]/self.joint_origins_inicial[joints[3]][1])
             l0=self.distancia_xyz([0, 0, 0],self.joint_origins_inicial[joints[1]])
             l1=self.distancia_xyz([0, 0, 0],self.joint_origins_inicial[joints[2]])
             l2=self.distancia_xyz([0, 0, 0],self.joint_origins_inicial[joints[3]])
             offsets_longitudes[leg]=[offset_1, offset_2, l1 , l2, l0 ] 
        return offsets_longitudes


    def joint_states_callback(self, msg: JointState):
        for leg, joints in self.legs_joints.items():
            try:
                theta1 = msg.position[msg.name.index(joints[0])]
                theta2 = msg.position[msg.name.index(joints[1])]
                theta3 = msg.position[msg.name.index(joints[2])]
            except ValueError:
                self.get_logger().warn(f"Articulaciones faltantes en joint_states para {leg}")
                continue


            # Posiciones relativas desde el URDF
            p_base = self.joint_origins_inicial[joints[0]]
            p_joint1 = self.joint_origins_inicial[joints[1]]
            p_joint2 = self.joint_origins_inicial[joints[2]]
            p_foot = self.joint_origins_inicial[joints[3]]

            # Aplicar transformaciones homogéneas en cadena
            T1 = self.matriz_homogenea_y(theta1, p_base)
            T2 = self.matriz_homogenea_x(theta2, p_joint1)
            T3 = self.matriz_homogenea_x(theta3, p_joint2)

            T12 = T1 @ T2
            T_final = T12 @ T3

            # Posiciones finales de cada articulación
            pos_joint1_world = T1 @ np.append(p_joint1, 1.0)
            pos_joint2_world = T12 @ np.append(p_joint2, 1.0)
            pos_foot_world = T_final @ np.append(p_foot, 1.0)

            self.angles[leg] = [theta1, theta2, theta3]
            self.positions[leg] = [p_base, pos_joint1_world[:3], pos_joint2_world[:3], pos_foot_world[:3]]
 
   
    
    
    def update_trajectory(self):
        # Recupera parámetros desde ROS 2: amplitud vertical, duración de balanceo, retardo, giro, abertura lateral
        a = self.get_parameter('amplitud').get_parameter_value().double_value
        balanceo = self.get_parameter('balanceo').get_parameter_value().double_value
        retardo = self.get_parameter('retardo').get_parameter_value().double_value
        giro = math.radians(self.get_parameter('giro').get_parameter_value().double_value)
        b = self.get_parameter('b_abertura').get_parameter_value().double_value
        cd = self.get_parameter('cd').get_parameter_value().double_value  # posible parámetro de corrección derecha
        ci = self.get_parameter('ci').get_parameter_value().double_value  # posible parámetro de corrección izquierda
        altura = self.get_parameter('altura').get_parameter_value().double_value  # altura máxima permitida del pie

        # Aumenta el contador de iteraciones (tiempo simulado)
        self.iterar = self.iterar + 1
        self.tiempo_transcurrido = self.variacion_tiempo_2 * self.iterar
        t = self.tiempo_transcurrido

        # Calcula el periodo total de un ciclo completo (dos patas se mueven mientras dos están en impulso)
        T = 2 * retardo + 2 * balanceo

        # Tiempo modulado: tiempo actual dentro del ciclo T
        t_mod = t % T

        # Desplazamiento longitudinal deseado del pie
        L = self.get_parameter('dezplazamiento').get_parameter_value().double_value

        # Variable normalizada [0,1] dentro de la fase de balanceo
        tau_balanceo = (t_mod - retardo) / balanceo

        # Variable normalizada [0,1] dentro de la fase de impulso
        tau_impulso = (t_mod - (2 * retardo + balanceo)) / balanceo

        # Fase inicial: tiempo de retardo antes de iniciar movimiento (fase muerta)
        if t_mod < retardo:
            pass

        # Fase de balanceo activo (el pie se eleva y avanza)
        elif t_mod < retardo + balanceo:
            # Movimiento vertical del pie (perfil suave tipo seno cuadrado)
            self.z_balanceo = a * (np.sin(np.pi * tau_balanceo))**2

            # Movimiento hacia adelante del pie con suavizado senoidal corregido
            self.y_balanceo = L * (tau_balanceo - (1.0 / (2.0 * math.pi)) * math.sin(2.0 * math.pi * tau_balanceo)) - L / 2

            # No hay movimiento lateral
            self.x_balanceo = 0

            # El pie en impulso permanece en el suelo (z=0)
            self.z_impulso = 0

            # Movimiento opuesto de impulso para contrabalanceo
            self.y_impulso = -L * (tau_balanceo - (1.0 / (2.0 * math.pi)) * math.sin(2.0 * math.pi * tau_balanceo)) + L / 2

            # Desplazamiento lateral negativo para estabilidad
            self.x_impulso = -b * (np.sin(np.pi * tau_balanceo))**2

        # Segunda fase de retardo entre movimientos
        elif t_mod < 2 * retardo + balanceo:
            pass

        # Fase de impulso activo (el pie que estaba en suelo ahora se eleva y avanza)
        elif t_mod < 2 * retardo + 2 * balanceo:
            # Movimiento lateral del pie en balanceo
            self.x_balanceo = b * (np.sin(np.pi * tau_impulso))**2

            # Movimiento de retroceso del pie (fase de impulso inversa)
            self.y_balanceo = -L * (tau_impulso - (1.0 / (2.0 * math.pi)) * math.sin(2.0 * math.pi * tau_impulso)) + L / 2

            # El pie no se eleva en esta fase
            self.z_balanceo = 0

            # El pie opuesto avanza y se eleva levemente
            self.y_impulso = L * (tau_impulso - (1.0 / (2.0 * math.pi)) * math.sin(2.0 * math.pi * tau_impulso)) - L / 2
            self.x_impulso = 0

            # Movimiento vertical (elevación) del pie en impulso con coseno para perfil suave
            self.z_impulso = a / 2 * (1 - math.cos(2 * math.pi * tau_impulso))

        # Reinicia el ciclo si se excede el tiempo total
        else:
            t_mod = 0


        

        lon=giro
        print(lon)
        
        vector_giro1=self.matriz_homogenea_z(lon,(0,0,0)) @ np.append((self.x_impulso,self.y_impulso,0), 1.0)
        vector_giro2=self.matriz_homogenea_z(-lon,(0,0,0)) @ np.append((self.x_balanceo,self.y_balanceo,0), 1.0)
        vector_giro3=self.matriz_homogenea_z(0.0*lon,(0,0,0)) @ np.append((-self.x_impulso,self.y_impulso,0), 1.0)
        vector_giro4=self.matriz_homogenea_z(0.0*lon,(0,0,0)) @ np.append((-self.x_balanceo,self.y_balanceo,0), 1.0)

      
        x_impulso=vector_giro1[0]
        y_impulso=vector_giro1[1]



        x_balanceo=vector_giro2[0]
        y_balanceo=vector_giro2[1]


        x_impulso_opuesto=vector_giro3[0]
        y_impulso_opuesto=vector_giro3[1]



        x_balanceo_opuesto=vector_giro4[0]
        y_balanceo_opuesto=vector_giro4[1]





        delta1 = np.array([x_balanceo_opuesto-0.0, ci*y_balanceo_opuesto, self.z_balanceo+altura])
        delta2 = np.array([x_impulso_opuesto+0.0, cd*y_impulso_opuesto, self.z_impulso+altura])
        # delta1 = np.array([x_balanceo, y_balanceo, self.z_balanceo])
        # delta2 = np.array([x_impulso, y_impulso, self.z_impulso])   
        delta3 = np.array([x_impulso-0.00, ci*y_impulso, self.z_impulso+altura])
        delta4 = np.array([x_balanceo+0.0, cd*y_balanceo, self.z_balanceo+altura])

        print(" x impulso: ",x_impulso)
        print(" y impulso: ",y_impulso)


      
     
        for leg in self.legs_joints:
            if leg not in self.positions:
                self.get_logger().warn(f"⚠️ No hay posición disponible para la pierna '{leg}', se omite generación de trayectoria.")
                continue  #lo que sigue después del continue se saltará y seguirá la siguiente iteracción con el for.
            self.D_tarjet[leg] = self.positions[leg][3]
            # self.publish_vector_marker(self.D_tarjet[leg])
            # Verificación específica de "back_de" (fuera del bucle)

        if len(self.D_tarjet) == 4 and self.D_tarjet_fijo_foto is None:  # Esto es para poder fijar los objetivos y que al moverse no se muevan juntos
            self.D_tarjet_fijo_foto = {k: v for k, v in self.D_tarjet.items()}
            self.D_tarjet_move = {k: v.copy() for k, v in self.D_tarjet_fijo_foto.items()}

            self.get_logger().info("✅ self.D_tarjet_move ha sido fijado.")

        if self.D_tarjet_fijo_foto is not None and len(self.D_tarjet_fijo_foto) == 4:# Esto es para poder fijar los objetivos y que al moverse no se muevan juntos
            self.D_tarjet_move["back_iz"] = self.D_tarjet_fijo_foto["back_iz"]+delta1*1
            self.D_tarjet_move["back_de"] = self.D_tarjet_fijo_foto["back_de"]+delta2*1
            self.D_tarjet_move["ade_iz"] = self.D_tarjet_fijo_foto["ade_iz"]+delta3*1
            self.D_tarjet_move["ade_de"] = self.D_tarjet_fijo_foto["ade_de"]+delta4*1


            # self.get_logger().info(f"📌 self.D_tarjet_move: {self.D_tarjet_move}")

    



    def angulos_theta(self):
        if self.D_tarjet_move is None:
          return  # Aún no se ha inicializado, se espera a que update_trajectory la cree
        #Calcular distancia
        Angulo={}
        position_angulos=[]
        for leg in self.legs_joints:
            # leg="back_de"
            if leg not in self.positions or leg not in self.D_tarjet_move:
                continue 
            # self.print_color(".          leg extremidad: " + str(leg), "94") 
            self.publish_vector_marker(self.D_tarjet_move["back_iz"])          
            p_hip = self.positions[leg][0]
            p_thigh = self.positions[leg][1]
            offset_1, offset_2, long_1, long_2, l0 = self.offset_y_long[leg]
            

            target_hip_vec= self.D_tarjet_move[leg]-p_hip #Distancia respecto objetivo referente a cadera
            # print("diferencia: ",target_hip_vec)
            distancia_D_hip_xz = self.distancia_xz( [0,0,0], target_hip_vec )
            # print("distancia_D_hip_xz: ",distancia_D_hip_xz)
            l0_xz_hip_to_thigh = self.distancia_xz(p_hip, p_thigh)
            # print(" Diferencia de cadera inicial y final: ", p_thigh-p_hip)
            alpha=math.atan(target_hip_vec[0]/target_hip_vec[2])
            # print("alfa: ",alpha)
            # print("l0_xz_hip_to_thigh: ",l0_xz_hip_to_thigh)
            
            beta=math.acos(l0_xz_hip_to_thigh/distancia_D_hip_xz)
            # print("beta: ",beta)


            if "iz" in leg:
                self.theta_1 = -(math.pi / 2 - alpha - beta)  # fórmula para izquierda
                # print("===============> de: ",leg)
            else:
                self.theta_1 = (math.pi / 2 + alpha - beta)  # fórmula para derecha
                # print("===============> iz: ",leg)
      

            #Vamos por theta 2.
            T1 = self.matriz_homogenea_y(-self.theta_1, p_hip)
            self.D_tarjet_cadera_proyectado_4v = T1 @ np.append(target_hip_vec, 1.0)# Acá ya está en el plano
            self.D_tarjet_cadera_proyectado=self.D_tarjet_cadera_proyectado_4v[:3]
            


            vec_proy_D_p1=self.D_tarjet_cadera_proyectado-p_thigh
            distancia_D_cadera_xyz = self.distancia_xyz( [0,0,0], vec_proy_D_p1 )
            phi_a=self.calcular_angulo__coseno(long_2,distancia_D_cadera_xyz,long_1) 
            phi_b=self.calcular_angulo__coseno(distancia_D_cadera_xyz,long_2,long_1)

            ang_ante_brazo=math.atan(vec_proy_D_p1[1]/vec_proy_D_p1[2])

            self.theta_2=math.pi/2-ang_ante_brazo-phi_a-offset_1

            self.theta_3=(offset_1-offset_2)-phi_b 
            
            # print("phi_a: ",phi_a)
            # print("phi_b: ",phi_b)
            # print("Angulo de theta_1: ",self.theta_1)
            # print("Angulo de theta_2: ",self.theta_2)     
            # print("Angulo de theta_3: ",self.theta_3)

            Angulo[leg]=[self.theta_1,self.theta_2,self.theta_3] 
       
       
       

        if all(k in Angulo for k in ['back_iz', 'back_de', 'ade_iz', 'ade_de']):
            position_angulos=Angulo['back_iz']+ Angulo['back_de']+Angulo['ade_iz']+Angulo['ade_de']
            # print(position_angulos)
            # # Tengo que preparar los ángulos para que estos ejecuten
            msg = JointTrajectory()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.joint_names = self.joint_names
            msg.header.stamp.sec = 0
            msg.header.stamp.nanosec= 0
            point = JointTrajectoryPoint()
            point.positions = position_angulos
            point.time_from_start.sec = 0
            point.time_from_start.nanosec = 5000000  # tiempo en nanosegundos
            msg.points = [point]
            # Publica el mensaje
            self.publisher_.publish(msg)


 

    def matriz_homogenea_y(self, theta, xyz):
        c, s = np.cos(theta), np.sin(theta)
        x, y, z = xyz
        return np.array([
            [ c, 0,  s, x],
            [ 0, 1,  0, y],
            [-s, 0,  c, z],
            [ 0, 0,  0, 1]
        ])

    def matriz_homogenea_x(self, theta, xyz):
        c, s = np.cos(theta), np.sin(theta)
        x, y, z = xyz
        return np.array([
            [ 1,  0,  0, x],
            [ 0,  c, -s, y],
            [ 0,  s,  c, z],
            [ 0,  0,  0, 1]
        ])
    def matriz_homogenea_z(self, theta, xyz):
        c, s = np.cos(theta), np.sin(theta)
        x, y, z = xyz
        return np.array([
            [ c, -s,  0, x],
            [ s,  c,  0, y],
            [ 0,  0,  1, z],
            [ 0,  0,  0, 1]
        ])
    def publish_vector_marker(self, vector, marker_id=0, radius=0.01):
        if vector is not None and len(vector) == 3:
            self.marker_publisher.publish_marker(
                vector[0],
                vector[1],
                vector[2],
                radius,
                marker_id
        )
        else:
             self.get_logger().warn("⚠️ El vector proporcionado no es válido.")

    # def publish_markers(self,):
    #     if hasattr(self, 'D_tarjet_move'):
    #         self.marker_publisher.publish_marker(
    #             self.D_tarjet_move[0],
    #             self.D_tarjet_move[1],
    #             self.D_tarjet_move[2],
    #             0.01, 0
    #         )
    #     # if hasattr(self, 'D_tarjet_cadera_proyectado'):
    #     #     self.marker_publisher.publish_marker(
    #     #         self.D_tarjet_cadera_proyectado[0],
    #     #         self.D_tarjet_cadera_proyectado[1],
    #     #         self.D_tarjet_cadera_proyectado[2],
    #     #         0.01, 0
    #     #     )
    #     else:
    #         self.get_logger().warn("⚠️ punto_alcanzar aún no ha sido definido.")
          
    def distancia_xz(self, p1, p2):
        dx = p2[0] - p1[0]
        dz = p2[2] - p1[2]
        return math.sqrt(dx**2 + dz**2)
    
    def distancia_xyz(self, p1, p2):
        dx = p2[0] - p1[0]
        dy = p2[1] - p1[1]        
        dz = p2[2] - p1[2]
        return math.sqrt(dx**2 +dy**2+ dz**2)

    def calcular_angulo__coseno(self,a, b, c):
        """
        Calcula el ángulo opuesto al lado 'a' en un triángulo con lados a, b y c.

        Retorna:
        - El ángulo en radianes.
        """
        try:
            cos_angulo = (b**2 + c**2 - a**2) / (2 * b * c)
            angulo_rad = math.acos(cos_angulo)
            return angulo_rad
        except ValueError:
            raise ValueError("Los lados no forman un triángulo válido.")
        
    def print_color(self,text, color_code="92"):  # verde por defecto
        print(f"\033[{color_code}m{text}\033[0m")

def main(args=None):
    rclpy.init(args=args)
    node = DirectKinematicsNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()
