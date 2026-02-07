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
        #print(self.links_map)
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


        ################################################################################
        # Crear un buffer y listener para obtener transformaciones de los links
        self.tf_buffer = Buffer()  #Espacio de memoria para tf2_ros
        self.tf_listener = TransformListener(self.tf_buffer, self) # actualización del buffer por cada cambio 
        print(self.tf_listener)
        ################################################################################
        # Ejecutar consulta de transformaciones tras un tiempo de espera

        self.d=0
        time.sleep(1) 
        self.get_transforms
        time.sleep(1) 
        self.timer = self.create_timer(0.001, self.get_transforms)

    # def cordenada(self,base,coordenada):
        
    #     a=base.transform.translation.y


    def coordenada(self, base: TransformStamped, coordenada: str) -> float:
        return getattr(base.transform.translation, coordenada, None)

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
            CaderaAntebrazo= self.tf_buffer.lookup_transform(cadera,antebrazo, rclpy.time.Time())
            CaderaBrazo= self.tf_buffer.lookup_transform(cadera,brazo, rclpy.time.Time())
            Caderapie = self.tf_buffer.lookup_transform(cadera,pie, rclpy.time.Time())

        except Exception as e:
                self.get_logger().warn(f"No se encontró transformación para {antebrazo}: {str(e)}")


        self.y0=BaseCadera.transform.translation.y
        self.z0=BaseCadera.transform.translation.z
        self.y1=BaseAntebrazo.transform.translation.y
        self.z1=BaseAntebrazo.transform.translation.z
        self.y2=BaseBrazo.transform.translation.y
        self.z2=BaseBrazo.transform.translation.z
        self.y3=BasePie.transform.translation.y
        self.z3=BasePie.transform.translation.z       
        print("  ")
        print(f"self.y0 = {self.y0}")
        print(f"self.z0 = {self.z0}")
        print(f"self.y1 = {self.y1}")
        print(f"self.z1 = {self.z1}")
        print(f"self.y2 = {self.y2}")
        print(f"self.z2 = {self.z2}")
        print(f"self.y3 = {self.y3}")
        print(f"self.z3 = {self.z3}")
        

        #para l0: cadera 
        self.l0 = math.sqrt(
                (self.y0-self.y1)** 2 + (self.z0-self.z1) ** 2
        )
        #para l1: antebrazo
        self.l1 = math.sqrt(
                (self.y1-self.y2)** 2 + (self.z1-self.z2) ** 2
        )
        #para l2: brazo
        self.l2 = math.sqrt(
                (self.y2-self.y3)** 2 + (self.z2-self.z3) ** 2
        )

        # Longitud de  punto (y3,z3) con (y1,z1)
        self.l3 = math.sqrt(
                (self.y1-self.y3)** 2 + (self.z1-self.z3) ** 2
        )       
        print("")
        print("Longitud de l0      :", self.l0)
        print("Longitud de l1      :", self.l1)
        print("Longitud de l2      :", self.l2)
        print("Longitud de l3      :", self.l3)        


        self.alfa_inicial=math.acos(
             ((self.y0-self.y1)*(self.y1-self.y2)+ (self.z0-self.z1)*(self.z1-self.z2))/ (self.l0*self.l1 )
             )
             
        self.theta_inicial=math.pi-math.acos(
             ((self.y1-self.y2)*(self.y2-self.y3)+ (self.z1-self.z2)*(self.z2-self.z3))/ (self.l1*self.l2 )
             )
        
        print("tehta theta_inicial : ", self.theta_inicial)
        print("alfa alfa_inicial   : ", self.alfa_inicial)            


        
    #Vamos hallar los angulos de la nueva posición.
   
        if self.d==0:
               self.d=-0.10
               print("d es 0.10")
        else:
               self.d=0
               print("d vuelve a ser cero")

        self.y3n=self.y3+self.d
        self.z3n=self.z3
        print(f"self.y3n = {self.y3n}")
        print(f"self.z3n = {self.z3n}")

      
      
        # Longitud de y3n 
        self.l3n   =math.sqrt( (self.y3n-self.y1)** 2 + (self.z3n-self.z1) ** 2 )
        # Longitud de  punto (y3n,z3n) con (y2,z2)
        self.l3n_l1=math.sqrt( (self.y3n-self.y2)** 2 + (self.z3n-self.z2) ** 2 )

        print("Estas es la longitud l3n    : ",self.l3n    )
        print("Estas es la longitud l3n_l1 : ",self.l3n_l1 )

        self.theta_nuevo = math.acos(  (self.l1 ** 2+ self.l2 ** 2 - self.l3n **2  )/(2*self.l1*self.l2))

        self.ganma_nuevo=math.acos(  (self.l1 ** 2+ self.l3n ** 2 - self.l2 **2 )/(2*self.l1*self.l3n)   )

        self.betha_nuevo=math.acos(  (self.l1 ** 2+ self.l3n ** 2 - self.l3n_l1 **2 )/(2*self.l1*self.l3n))

        self.alfa_nuevo=self.betha_nuevo-self.ganma_nuevo

        print(f"self.theta_nuevo = {self.theta_nuevo} rad ({math.degrees(self.theta_nuevo)}°)")
        print(f"self.ganma_nuevo = {self.ganma_nuevo} rad ({math.degrees(self.ganma_nuevo)}°)")
        print(f"self.betha_nuevo = {self.betha_nuevo} rad ({math.degrees(self.betha_nuevo)}°)")
        print(f"self.alfa_nuevo = {self.alfa_nuevo} rad ({math.degrees(self.alfa_nuevo)}°)")

        #Comandos a enviar:
        self.joint_theta=self.theta_inicial-self.theta_nuevo
        self.joint_alfa=self.alfa_nuevo

        print(f"self.joint_theta = {self.joint_theta} rad ({math.degrees(self.joint_theta)}°)")
        print(f"self.joint_alfa = {self.joint_alfa} rad ({math.degrees(self.joint_alfa)}°)")

    
       





        # print(self.alfa01)
#####
# calcular nueva posición. 

    


                                
 


                
    def quaternion_to_euler(self, quaternion):
        """
        Convierte un cuaternión a ángulos de Euler (roll, pitch, yaw).
        :param quaternion: Un objeto con atributos x, y, z, w (de un TransformStamped)
        :return: (roll, pitch, yaw) en radianes
        """
        # Extraer los valores del cuaternión
        x = quaternion.x
        y = quaternion.y
        z = quaternion.z
        w = quaternion.w

        # Convertir cuaternión a (roll, pitch, yaw)
        roll, pitch, yaw = tf_transformations.euler_from_quaternion([x, y, z, w])

        return roll, pitch, yaw



    def print_transform(self, link_name, transform: TransformStamped):
        """Imprime la posición y orientación de un link en el espacio."""
        quaternion = transform.transform.rotation
        roll, pitch, yaw = self.quaternion_to_euler(quaternion)

        self.get_logger().info(f"\n🔹 Link: {link_name}")
        self.get_logger().info(f"  - 📍 Posición (x, y, z): {transform.transform.translation.x}, "
                               f"{transform.transform.translation.y}, {transform.transform.translation.z}")
        self.get_logger().info(f"  - 🔄 Orientación (x, y, z, w): {transform.transform.rotation.x}, "
                               f"{transform.transform.rotation.y}, {transform.transform.rotation.z}, "
                               f"{transform.transform.rotation.w}")
        self.get_logger().info(f"  - 🔄 Angulo Euler (roll, pitch, yaw): {roll}, {pitch}, {yaw}, ")



       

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
