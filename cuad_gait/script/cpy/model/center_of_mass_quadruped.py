# model/center_of_mass_quadruped.py
from __future__ import annotations
import numpy as np
from typing import Dict, List
from model.transformaciones import Transformaciones as Tf

class CenterOfMassQuadruped:
    def __init__(self, urdf):
        self.U = urdf
        self.jm = self.U.joints_map
        self._v4 = np.ones(4, dtype=float)

    # def _T_links_leg(self, leg: str, angles: Dict[str, List[float]]):
    #     θ1, θ2, θ3 = angles[leg]
    #     j0, j1, j2 = self.jm[leg][0], self.jm[leg][1], self.jm[leg][2]

    #     p0 = self.U.listado_vector_final_joints[j0]
    #     p1 = self.U.listado_vector_final_joints[j1]
    #     p2 = self.U.listado_vector_final_joints[j2]

    #     T1   = Tf.Ty(θ1, p0)
    #     T2   = Tf.Tx(θ2, p1)
    #     T3   = Tf.Tx(θ3, p2)
    #     T12  = T1 @ T2
    #     T123 = T12 @ T3
    #     return T1, T12, T123
    
           
        
    def _T_links_leg(self, leg: str, angles):
        θ1, θ2, θ3 = angles[leg]
        j0, j1, j2 = self.jm[leg][0], self.jm[leg][1], self.jm[leg][2]

        p0 = self.U.listado_vector_final_joints[j0]
        p1 = self.U.listado_vector_final_joints[j1]
        p2 = self.U.listado_vector_final_joints[j2]

        T1   = Tf.Ty(θ1, p0)
        T12  = Tf.compose(T1, Tf.Tx(θ2, p1))
        T123 = Tf.compose(T12, Tf.Tx(θ3, p2))
        return T1, T12, T123
        

    def compute(self, angles: Dict[str, List[float]]) -> np.ndarray | None:
        if not angles:
            return None

        num = np.zeros(3, dtype=float)
        M = 0.0
        v4 = self._v4
        v4[3] = 1.0

        # torso
        base = getattr(self.U, "base_link", "base_link")
        if base in self.U.inertials:
            d0 = self.U.inertials[base]
            m0 = float(d0["m"])
            c0 = np.asarray(d0["com"], dtype=float)
            num += m0 * c0
            M += m0

        # piernas
        for leg in self.jm.keys():
            if leg not in angles:
                continue

            try:
                T1, T12, T123 = self._T_links_leg(leg, angles)
            except KeyError:
                continue

            j_hip, j_knee, j_ank = self.jm[leg][0], self.jm[leg][1], self.jm[leg][2]
            l_th = self.U.joint_child.get(j_hip,  None)
            l_sh = self.U.joint_child.get(j_knee, None)
            l_ft = self.U.joint_child.get(j_ank,  None)
            # muslo
            if l_th in self.U.inertials:
                d = self.U.inertials[l_th]
                num += float(d["m"]) * Tf.aplicar(T1, d["com"])
                M   += float(d["m"])

            # pierna
            if l_sh in self.U.inertials:
                d = self.U.inertials[l_sh]
                num += float(d["m"]) * Tf.aplicar(T12, d["com"])
                M   += float(d["m"])

            # pie
            if l_ft in self.U.inertials:
                d = self.U.inertials[l_ft]
                num += float(d["m"]) * Tf.aplicar(T123, d["com"])
                M   += float(d["m"])
                
        return None if M <= 0.0 else (num / M)
