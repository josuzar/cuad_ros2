#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
from rcl_interfaces.msg import SetParametersResult

# TUS IMPORTACIONES ORIGINALES
from adaptar.conf_robot import RobotConfig
from adaptar.urdf_loader import URDFLoader
from model.inverse_kinematics_leg import InverseKinematicsLegged
from model.inverse_kinematics_quadruped import InverseKinematicsQuadruped
from control.JointCommandPublisher import JointCommandPublisher

class QuadrupedBase(Node):
    """
    CLASE PADRE: Se encarga de la configuración, URDF, IK y conexión con ROS.
    No decide cuándo moverse, solo ofrece las herramientas.
    """

    def __init__(self, node_name='quadruped_base'):
        super().__init__(node_name)

        # 1. PARÁMETROS (Tus parámetros originales)
        self.declare_parameter('z_pie', -0.25)
        # ... (declara aquí el resto de tus parámetros x, y si los necesitas) ...
        
        self.z_pie = float(self.get_parameter('z_pie').value)
        # Carga el resto de variables aquí...

        # 2. CARGA DE CONFIGURACIÓN Y URDF
        self.config = RobotConfig("cuad_gait", "joints_maps.yaml", "links_maps_2.yaml")
        self.links_map = self.config.get_links_map()
        self.joints_map = self.config.get_legs_joints()
        self.urdf = URDFLoader(pkg='cuad_description',
                               urdf_file='descripcion_robot_modelo_contacto_geometria.urdf',
                               joints_map=self.joints_map)

        # 3. PREPARAR CINEMÁTICA
        self.extremidad = InverseKinematicsLegged(
            self.joints_map,
            self.urdf.listado_vector_final_joints,
            self.urdf.link_offsets
        )
        self.ik_solver = InverseKinematicsQuadruped(self.extremidad)

        # 4. CALCULAR "HOME" (Punto Cero)
        # Esto es vital: pies_home es la referencia (0,0,0) para el trote
        self.pies_home = self._calcular_postura_inicial()

        # 5. PUBLICADOR (Configurado para alta frecuencia)
        # Usamos tu clase optimizada con 8ms
        self.enviar_angulos = JointCommandPublisher(
            self,
            self.joints_map,
            topic="/joint_group_effort_controller/joint_trajectory",
            dt_s=0.008,   # 8ms (Sincronizado con tus 250Hz hardware)
            n_interp=2
        )
        
        # Callback para cambios en vivo
        self.add_on_set_parameters_callback(self._on_param_change)
        
        self.get_logger().info("BASE: Configuración cargada. Listo para heredar.")

    def _calcular_postura_inicial(self) -> dict:
        """ Tu lógica original para calcular x,y,z base """
        pies = {}
        for leg in self.joints_map:
            js = self.joints_map[leg]
            joint_ref_1 = js[0]
            joint_ref_2 = js[1]
            p_ref_1 = self.urdf.listado_vector_final_joints[joint_ref_1]
            p_ref_2 = self.urdf.listado_vector_final_joints[joint_ref_2]
            p_ref = p_ref_1 + p_ref_2
            
            # Usamos los offsets definidos en parámetros o el cálculo original
            pies[leg] = np.array(
                [float(p_ref[0]), float(p_ref[1]), self.z_pie],
                dtype=float
            )
        return pies

    def _on_param_change(self, params):
        """ Actualiza pies_home si cambias params en caliente """
        for param in params:
            if param.name == "z_pie":
                self.z_pie = float(param.value)
                self.pies_home = self._calcular_postura_inicial()
                self.get_logger().info(f"Base actualizada. Nuevo Z: {self.z_pie}")
        return SetParametersResult(successful=True)