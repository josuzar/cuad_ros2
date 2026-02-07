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


class DirectKinematicsNode(Node):
    def __init__(self):
        super().__init__('direct_kinematics_node')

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
        self.D_tarjet = {}  # Inicialización del objetivo del pie

        self.marker_publisher = MarkerPublisher()

        self.create_subscription(JointState, '/joint_states', self.joint_states_callback, 10)
        self.create_timer(0.1, self.update_trajectory)
        self.create_timer(0.1, self.angulos_theta)       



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
        delta = np.array([0.10, 0.20, 0.05])
        for leg in self.legs_joints:
            if leg not in self.positions:
                continue
            self.D_tarjet[leg] = self.positions[leg][3] + delta
            self.publish_vector_marker(self.D_tarjet[leg])




    def angulos_theta(self):
        #Calcular distancia

        for leg in self.legs_joints:
            if leg not in self.positions or leg not in self.D_tarjet:
                continue 

            if 'back_iz' not in self.positions:
                    self.get_logger().warn("⚠️ 'back_iz' aún no disponible en posiciones.")
                    return

            p_hip = self.positions[leg][0]
            p_thigh = self.positions[leg][1]
            offset_1, offset_2, l1, l2, l0 = self.offset_y_long[leg]
            
        
            #self.publish_vector_marker(p_hip)
            # self.publish_vector_marker(p_thigh) 
            # print("p_hip: ", p_hip)
            # print("D_tarjet: ",self.D_tarjet['back_iz'])
            target_hip_vec= self.D_tarjet[leg]-p_hip #Distancia respecto objetivo referente a cadera
            # print("diferencia: ",target_hip_vec)
            distancia_D_cadera_xz = self.distancia_xz( [0,0,0], target_hip_vec )
            # print("distancia_D_cadera_xz: ",distancia_D_cadera_xz)
            l0_xz_hip_to_thigh = self.distancia_xz(p_hip, p_thigh)
            # print("angulo diferencia: ", p_thigh-p_hip)
            alfa=math.atan(target_hip_vec[0]/target_hip_vec[2])
            # print("alfa: ",alfa)
            # print("l0_xz_hip_to_thigh: ",l0_xz_hip_to_thigh)

            beta=math.acos(l0_xz_hip_to_thigh/distancia_D_cadera_xz)
            print("beta: ",beta)
            self.theta_1=-(math.pi/2 -alfa-beta)
        

            #Vamos por theta 2.
            ofset_1=self.offset_y_long['back_iz'][0]
            ofset_2=self.offset_y_long['back_iz'][1]
            long_1=self.offset_y_long['back_iz'][2]
            long_2=self.offset_y_long['back_iz'][3]
            print("Ofset_1: " , ofset_1) 
            print("Ofset_2: " , ofset_2) 
            T1 = self.matriz_homogenea_y(-self.theta_1, p_hip)
            self.D_tarjet_cadera_plano_4v = T1 @ np.append(target_hip_vec, 1.0)# Acá ya está en el plano
            # Habría que ver 


            self.D_tarjet_cadera_plano=self.D_tarjet_cadera_plano_4v[:3]
            # self.publish_vector_marker(self.D_tarjet_cadera_plano) 
            
            print("punto real de D: ", self.D_tarjet['back_iz'])
            print("proyectado:      ",self.D_tarjet_cadera_plano) 
            print("distancia obj: ",self.distancia_xyz([0,0,0],target_hip_vec)  )  
            print("distancia obx: ",self.distancia_xyz([0,0,0],self.D_tarjet_cadera_plano-p_hip)  )  

            v_p1_D_target=self.D_tarjet_cadera_plano-p_thigh
            #primer intento de conseguir theta 2
            distancia_D_cadera_xyz = self.distancia_xyz( [0,0,0], v_p1_D_target )
            phi_a=self.calcular_angulo__coseno(long_2,distancia_D_cadera_xyz,long_1) 
            phi_b=self.calcular_angulo__coseno(distancia_D_cadera_xyz,long_2,long_1)

            ang_ante_brazo=math.atan(v_p1_D_target[1]/v_p1_D_target[2])

            self.theta_2=math.pi/2-ang_ante_brazo-phi_a-ofset_1
            self.theta_3=(ofset_1-ofset_2)-phi_b 
            
            print("phi_a: ",phi_a)
            print("phi_b: ",phi_b)
            print("Angulo de theta_1: ",self.theta_1)
            print("Angulo de theta_2: ",self.theta_2)     
            print("Angulo de theta_3: ",self.theta_3)        
   
        #primer intento de conseguir theta 3


 



        # print("x obj- cadera: ",target_hip_vec[0])
        # print("z obj- cadera: ",target_hip_vec[2])
        # print("alcanzar:",target_hip_vec)
        # print("p_hip: ", p_hip)
        # print("p_thigh: ", p_thigh)
        # print("alfa: ", alfa)
        # print("beta: ",beta)
        # print("theta_1: ", self.theta_1)
        # print("l0_xz_hip_to_thigh: ",l0_xz_hip_to_thigh)
        # print("d_cade_obj: ",distancia_D_cadera_xz)
        # print()
    

 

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
    #     if hasattr(self, 'D_tarjet'):
    #         self.marker_publisher.publish_marker(
    #             self.D_tarjet[0],
    #             self.D_tarjet[1],
    #             self.D_tarjet[2],
    #             0.01, 0
    #         )
    #     # if hasattr(self, 'D_tarjet_cadera_plano'):
    #     #     self.marker_publisher.publish_marker(
    #     #         self.D_tarjet_cadera_plano[0],
    #     #         self.D_tarjet_cadera_plano[1],
    #     #         self.D_tarjet_cadera_plano[2],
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

def main(args=None):
    rclpy.init(args=args)
    node = DirectKinematicsNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()
