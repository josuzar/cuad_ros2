#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np

from adaptar.conf_robot import RobotConfig
from adaptar.urdf_loader import URDFLoader


from model.inverse_kinematics_leg import InverseKinematicsLegged
from model.inverse_kinematics_quadruped import InverseKinematicsQuadruped
from control.JointCommandPublisher import JointCommandPublisher

from rcl_interfaces.msg import SetParametersResult



class StandInitNode(Node):
    """
    Nodo ROS 2 para calcular la postura inicial (STAND) de un robot cuadrúpedo.

    - x, y del pie: tomados del joint antebrazo_brazo (URDF)
    - z del pie   : impuesto por el usuario
    - No ejecuta marcha
    - No publica trayectorias
    """

    def __init__(self):
        super().__init__('stand_init_node')

        # --------------------------------
        # PARÁMETROS
        # --------------------------------
        self.declare_parameter('z_pie', -0.25)
        self.declare_parameter('x_pie_1', 0.25)
        self.declare_parameter('x_pie_2', 0.25)
        self.declare_parameter('x_pie_3', 0.25)
        self.declare_parameter('x_pie_4', 0.25)
        self.declare_parameter('y_pie_1', 0.25)
        self.declare_parameter('y_pie_2', 0.25)
        self.declare_parameter('y_pie_3', 0.25)
        self.declare_parameter('y_pie_4', 0.25) 

        
        self.z_pie = float(self.get_parameter('z_pie').value)
        self.x_pie_1 = float(self.get_parameter('x_pie_1').value)
        self.y_pie_1 = float(self.get_parameter('y_pie_1').value)        
        self.x_pie_2 = float(self.get_parameter('x_pie_2').value)
        self.y_pie_2 = float(self.get_parameter('y_pie_2').value)        
        self.x_pie_3 = float(self.get_parameter('x_pie_3').value)
        self.y_pie_3 = float(self.get_parameter('y_pie_3').value)        
        self.x_pie_4 = float(self.get_parameter('x_pie_4').value)
        self.y_pie_4 = float(self.get_parameter('y_pie_4').value)        

        self.angulo_pos_inicial=None
        # --------------------------------
        # CARGA DE CONFIGURACIÓN Y URDF
        # --------------------------------




        self.config = RobotConfig("cuad_gait", "joints_maps.yaml", "links_maps_2.yaml")
        self.links_map = self.config.get_links_map()
        self.joints_map = self.config.get_legs_joints()
        self.urdf = URDFLoader(pkg= 'cuad_description',
                               urdf_file = 'descripcion_robot_modelo_contacto_geometria.urdf',
                               joints_map  = self.joints_map)


        # --------------------------------
        # POSTURA INICIAL (STAND)
        # --------------------------------
        self.extremidad=InverseKinematicsLegged(
            self.joints_map,
            self.urdf.listado_vector_final_joints,
            self.urdf.link_offsets)
        self.Ik_postura_inicial=InverseKinematicsQuadruped(self.extremidad)   
        
        self.pies_iniciales = self._calcular_postura_inicial()
        
        self.angulo_pos_inicial=self.Ik_postura_inicial.solve(self.pies_iniciales)
        print(self.angulo_pos_inicial)


        self.timerr=0.012
        self.enviar_angulos = JointCommandPublisher(self,
                                            self.joints_map,
                                            topic="/joint_group_effort_controller/joint_trajectory",
                                            dt_s=self.timerr,   # 0.012
                                            n_interp=3)

        self.enviar_angulos.publish(self.angulo_pos_inicial)
        self._imprimir_postura()

        self.get_logger().info("Postura inicial calculada correctamente.")
        
        self.add_on_set_parameters_callback(self._on_param_change)




        
        




    # =========================================================
    # CÁLCULO DE POSTURA INICIAL
    # =========================================================
    def _calcular_postura_inicial(self) -> dict:
        """
        Calcula la posición inicial (x,y,z) del pie de cada pata
        en el marco del torso (base_link).
        Salida:
                {
                'back_iz': np.array([x, y, z]),
                'back_de': np.array([x, y, z]),
                'ade_iz' : np.array([x, y, z]),
                'ade_de' : np.array([x, y, z])
                }
        """
        pies = {}

        for leg in self.joints_map:
            js = self.joints_map[leg]

            # Joint de referencia geométrica
            joint_ref_1 = js[0]   # antebrazo_brazo_*
            joint_ref_2 = js[1]   # antebrazo_brazo_*

            
            p_ref_1 = self.urdf.listado_vector_final_joints[joint_ref_1]
            p_ref_2 = self.urdf.listado_vector_final_joints[joint_ref_2]
            print(leg)
            p_ref=p_ref_1+p_ref_2
            print(p_ref)


            pies[leg] = np.array(
                [float(p_ref[0]), float(p_ref[1]), self.z_pie],
                dtype=float
            )
        print(pies)
        return pies
   
   
    

    

    # =========================================================
    # SALIDA POR CONSOLA
    # =========================================================
    def _imprimir_postura(self):
        print("\nPOSTURA INICIAL DEL ROBOT (STAND)")
        print("--------------------------------")
        for leg, p in self.pies_iniciales.items():
            print(f"{leg:8s} → x={p[0]: .4f}  y={p[1]: .4f}  z={p[2]: .4f}")
        print(" angulos calculados")
        print(self.angulo_pos_inicial)


# =========================================================
# MAIN
# =========================================================





    def _on_param_change(self, params):
        """
        Callback ROS2: se ejecuta cada vez que un parámetro cambia.
        Si cambia z_pie → recalcula postura, IK y publica ángulos.
        """
        for param in params:
            if param.name == "z_pie":
                self.get_logger().info(f"z_pie actualizado a {param.value:.3f}")

                # 1. Actualizar parámetro interno
                self.z_pie = float(param.value)

                # 2. Recalcular postura cartesiana
                self.pies_iniciales = self._calcular_postura_inicial()

                # 3. Recalcular cinemática inversa
                self.angulo_pos_inicial = self.Ik_postura_inicial.solve(
                    self.pies_iniciales
                )

                # 4. Publicar nuevos ángulos
                if self.angulo_pos_inicial:
                    self.enviar_angulos.publish(self.angulo_pos_inicial)

                # 5. Mostrar por consola
                self._imprimir_postura()

        return SetParametersResult(successful=True)

def main():
    rclpy.init()
    node = StandInitNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
