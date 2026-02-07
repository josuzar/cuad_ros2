#!/usr/bin/env python3
from __future__ import annotations
import numpy as np

from adaptar.conf_robot import RobotConfig
from adaptar.urdf_loader import URDFLoader
from model.inverse_kinematics_leg import InverseKinematicsLegged
from model.inverse_kinematics_quadruped import InverseKinematicsQuadruped
from model.center_of_mass_quadruped import CenterOfMassQuadruped


class QuadrupedModel:
    """
    Modelo geométrico y cinemático del cuadrúpedo (sin ROS).
    Mantiene estado interno y recalcula cuando cambian parámetros.
    """

    def __init__(self):
        # ----------------------------
        # Parámetros internos (default)
        # ----------------------------
        self.z_pie: float = -0.25

        # ----------------------------
        # Configuración y URDF
        # ----------------------------
        self.config = RobotConfig(
            "cuad_gait",
            "joints_maps.yaml",
            "links_maps_2.yaml"
        )
        self.joints_map = self.config.get_legs_joints()
        self.links_map = self.config.get_links_map()

        self.urdf = URDFLoader(
            pkg="cuad_description",
            urdf_file="descripcion_robot_modelo_contacto_geometria.urdf",
            joints_map=self.joints_map
        )

        # ----------------------------
        # Cinemática inversa
        # ----------------------------
        self.ik_leg = InverseKinematicsLegged(
            self.joints_map,
            self.urdf.listado_vector_final_joints,
            self.urdf.link_offsets
        )
        self.ik_quad = InverseKinematicsQuadruped(self.ik_leg)

        # ----------------------------
        # Estado derivado
        # ----------------------------
        self._recompute_home()

        # ----------------------------
        # Estado configurando el centro de masa
        # ----------------------------        

        self.centro_masa=CenterOfMassQuadruped(self.urdf)





    # =========================================================
    # API pública (el Node solo usa esto)
    # =========================================================

    def set_z_pie(self, z_pie: float):
        """Actualiza z_pie y recalcula postura HOME."""
        z = float(z_pie)
        if z == self.z_pie:
            return  # evita recomputar si no cambió
        self.z_pie = z
        self._recompute_home()

    # =========================================================
    # Lógica interna
    # =========================================================

    def _recompute_home(self):
        self.pies_home = self._calcular_postura_inicial()
        self.angulos_home = self.ik_quad.solve(self.pies_home)

    def _calcular_postura_inicial(self) -> dict[str, np.ndarray]:
        pies: dict[str, np.ndarray] = {}
        for leg, js in self.joints_map.items():
            p1 = self.urdf.listado_vector_final_joints[js[0]]
            p2 = self.urdf.listado_vector_final_joints[js[1]]
            p = p1 + p2
            pies[leg] = np.array(
                [float(p[0]), float(p[1]), self.z_pie],
                dtype=float
            )
        return pies
