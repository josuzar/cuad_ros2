#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from xml.etree import ElementTree as ET
import subprocess
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import TransformStamped
import tf_transformations
from ament_index_python.packages import get_package_share_directory
import os
import yaml
from urdf_parser_py.urdf import URDF
import math
import time
import numpy as np
from marker_publisher import MarkerPublisher


class URDFPoseExtractor(Node):
    def __init__(self):
        super().__init__('simple_urdf_pose_extractor')
        #### piernas 
        self.piernas=["cadera_back_iz","cadera_back_iz","cadera_back_de","cadera_ade_iz"]


        package_name = "cuad_gait"
        yaml_filename = "links_maps.yaml"
        yaml_path = os.path.join(get_package_share_directory(package_name), "config", yaml_filename)

        #################################################################################
        ############   Todo esto debe de ser leído desde un parametros de ROS2   ########
        #################################################################################
        self.links_map = self.load_links_map(yaml_path)
        print(self.links_map)
        if not self.links_map:
            self.get_logger().error("No se pudo cargar el mapa de links desde el archivo YAML.")
            return
        # Imprimir el mapa de links cargado( Remplazar luego con parametros.)
        self.get_logger().info("📌 Links Map cargado desde YAML:")

        #Accediendo a extremidades
        self.indexExtremidad = [key for key in self.links_map.keys() if key != 'base']
        self.extremidades=[]
        for i in range(0,4):
           self.extremidades.append(self.links_map[self.indexExtremidad[i]])
        #Ahroa puedo acceder a cada extremidad con solo con indices y subindice

        ################################################################################
        # Crear un buffer y listener para obtener transformaciones de los links
        self.tf_buffer = Buffer()  #Espacio de memoria para tf2_ros
        self.tf_listener = TransformListener(self.tf_buffer, self) # actualización del buffer por cada cambio 
        print(" Selftf_listerner: ", self.tf_listener)
        ################################################################################
        # Ejecutar consulta de transformaciones tras un tiempo de espera


        # Inicializar subsistemas
        self.marker_publisher = MarkerPublisher()

        self.d=[ 0.0, 0.0, 0.0 ]
        time.sleep(1) 
        self.get_transforms
        time.sleep(1) 
        self.timer = self.create_timer(0.1, self.get_transforms) # 
        self.timer_trayectoria = self.create_timer(0.1, self.trayectoria)
        self.timer_angulos= self.create_timer(0.1, self.angulos_theta)

    # def cordenada(self,base,coordenada):
        
    #     a=base.transform.translation.y



    def get_transforms(self):
        """Obtiene la posición y orientación de los joints en el espacio."""
        cadera = self.extremidades[0][0]   # Asegúrate de que el nombre es correcto en tu URDF
        antebrazo = self.extremidades[0][1]  
        brazo = self.extremidades[0][2] 
        pie=self.extremidades[0][3]
        base="base_link"
        print(cadera," ", antebrazo," ",brazo," ", pie)

        try:
            BaseCadera = self.tf_buffer.lookup_transform(base, cadera, rclpy.time.Time())
            BaseAntebrazo=self.tf_buffer.lookup_transform(base, antebrazo, rclpy.time.Time())
            BaseBrazo=self.tf_buffer.lookup_transform(base, brazo, rclpy.time.Time())
            BasePie= self.tf_buffer.lookup_transform(base,pie, rclpy.time.Time())
            # CaderaAntebrazo= self.tf_buffer.lookup_transform(cadera,antebrazo, rclpy.time.Time())
            # CaderaBrazo= self.tf_buffer.lookup_transform(cadera,brazo, rclpy.time.Time())
            # Caderapie = self.tf_buffer.lookup_transform(cadera,pie, rclpy.time.Time())

        except Exception as e:
                self.get_logger().warn(f"No se encontró transformación para {antebrazo}: {str(e)}")

        self.cadera_back_iz     = self.to_array(BaseCadera)
        self.antebrazo_back_iz  = self.to_array(BaseAntebrazo)
        self.pierna_back_iz     = self.to_array(BaseBrazo)
        self.pie_back_iz        = self.to_array(BasePie)




        
    #Vamos hallar los angulos de la nueva posición.


    def trayectoria(self):
        self.d = np.array([0.1, 0.0, 0.0]) 
        self.D_tarjet=self.pie_back_iz+self.d
        self.publish_markers()


    def angulos_theta(self):
        #Calcular distancia
        p0=self.cadera_back_iz # Cadera
        p1=self.antebrazo_back_iz # hombro
        D_tarjet_cadera= self.D_tarjet-p0 #Distancia respecto objetivo referente a cadera
        distancia_D_cadera = self.distancia_xz( p0, D_tarjet_cadera )
        print("x obj- cadera: ",D_tarjet_cadera[0])
        print("z obj- cadera: ",D_tarjet_cadera[2])
        print("alcanzar:",D_tarjet_cadera)
        print("p0: ", p0)

        print("p1: ", p1)

        l0 = self.distancia_xz(p0, p1)

        alfa=math.atan(D_tarjet_cadera[0]/D_tarjet_cadera[2])
        beta=math.acos(l0/distancia_D_cadera)
        self.theta_1=-(math.pi/2 -alfa-beta)
        print("alfa: ", alfa)
        print("beta: ",beta)
        print("theta_1: ", self.theta_1)
        print("l0: ",l0)
        print("d_cade_obj: ",distancia_D_cadera)
        print()
       





    def publish_markers(self):
        if hasattr(self, 'D_tarjet'):
            self.marker_publisher.publish_marker(
                self.D_tarjet[0],
                self.D_tarjet[1],
                self.D_tarjet[2],
                0.01, 0
            )
        else:
            self.get_logger().warn("⚠️ punto_alcanzar aún no ha sido definido.")
            

    def load_links_map(self, file_path):
        """Carga el mapa de links desde un archivo YAML."""
        print(file_path)
        if not os.path.exists(file_path):
            self.get_logger().error(f"El archivo {file_path} no existe.")
            return None

        try:
            with open(file_path, 'r') as file:
                yaml_data = yaml.safe_load(file)
            return yaml_data.get('ros_parameters', {}).get('links_map', {})

        except Exception as e:
            self.get_logger().error(f"Error al leer el archivo YAML: {str(e)}")
            return None
        
    def distancia_xz(self, p1, p2):
        dx = p2[0] - p1[0]
        dz = p2[2] - p1[2]
        return math.sqrt(dx**2 + dz**2)
    
    def to_array(self, transform):
        t = transform.transform.translation
        return np.array([t.x, t.y, t.z])

def main():
    rclpy.init()
    node = URDFPoseExtractor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

##tuve que actualizar 
# pip install --upgrade transforms3d
