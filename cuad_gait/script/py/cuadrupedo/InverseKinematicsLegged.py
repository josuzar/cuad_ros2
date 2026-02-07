
#!/usr/bin/env python3
import numpy as np
import math



class InverseKinematicsLegged:
    """
    IK por pierna (3-DOF) usando geometría plana + proyección en cadera.
    No publica: solo retorna θ1, θ2, θ3 por pierna [rad].
    Requiere coherencia de marcos: p_target y positions deben estar en marco torso.
    """

    def __init__(self, legs_joints: dict[str, list[str]],
                       joint_origins: dict[str, np.ndarray],
                       link_offsets: dict[str, list[float]]):
        """
        link_offsets[leg] = [offset_1, offset_2, l1, l2, l0]
        - l1: muslo, l2: pierna, l0: vector base (si lo usas)
        """
        self.legs_joints  = legs_joints    # de RobotConfiguración, su forma: [nombre extremidad: {torso_cadera, cadera_antebrazo, antebrazo_brazo, brazo_final} ]
        self.joint_origins = joint_origins # De URDFLoader, su forma: [Articulacion:{ x, y, z}]  Posiciones iniciales desde el archivo CAD
        self.link_offsets = link_offsets   # De URDFLoader , su forma es un arreglo previamente calculado, los off_set.

    @staticmethod
    def _clip_acos(x: float) -> float:
        return math.acos(max(-1.0, min(1.0, x)))


    @staticmethod
    def _dist_xz(p: np.ndarray) -> float:
        return math.hypot(float(p[0]), float(p[2]))


    @staticmethod
    def _dist_xyz(p: np.ndarray) -> float:
        return float(np.linalg.norm(p))


    @staticmethod
    def _Ty(theta: float, xyz: np.ndarray) -> np.ndarray:
        """Transformada homogénea: rotación en Y y traslación xyz del eje de la cadera."""
        c, s = math.cos(theta), math.sin(theta)
        x, y, z = map(float, xyz)
        return np.array([[ c, 0.,  s, x],
                         [0., 1., 0., y],
                         [-s, 0.,  c, z],
                         [0., 0., 0., 1.]], dtype=float)

    def solve(self,
              posicion_objetivo: dict[str, np.ndarray]
              ) -> dict[str, list[float]]:
        """
        posicion_objetivo[leg] = p_target (x,y,z) del pie en marco torso.
        current_positions[leg] = [p_hip, p_thigh, p_knee, p_foot] en marco torso (como generas en ProcesadorDeAngulos).
        return: {leg: [theta_1, theta_2, theta_3]} en radianes.
        """
        
        if not posicion_objetivo or not self.joint_origins:
            return {}

        ang = {}
        for leg, p_target in posicion_objetivo.items():
            # if leg not in current_positions or leg not in self.link_offsets:
            #     continue

            p_hip   = self.joint_origins[self.legs_joints[leg][0]]   # origen de cadera en marco torso
            p_thigh = self.joint_origins[self.legs_joints[leg][1]]+p_hip    # posición del joint 1 transformado al torso
            
            # print("Joints: ",self.legs_joints[leg])
            # print("cadera: ",leg," punto",p_hip)
            # print("muslo: ", leg," punto",p_thigh)

            off1, off2, l1, l2, _l0 = self.link_offsets[leg]
            

            # Vector cadera → objetivo (en marco torso)
            v_hip_tgt = p_target - p_hip
            d_xz      = self._dist_xz(v_hip_tgt)
            
            d_hip_th  = self._dist_xz(p_thigh - p_hip)
            

            # Ángulo de yaw relativo al eje Z (plano XZ)
            alpha = math.atan(float(v_hip_tgt[0])/ float(v_hip_tgt[2]))
            beta   = self._clip_acos(d_hip_th / d_xz)
            theta1 = -(math.pi/2 - alpha - beta)  if "iz" in leg else  (math.pi/2 + alpha - beta)
            #print("angulo theta:",theta1)

            # Proyección al marco de cadera rotando -θ1
            T1   = self._Ty(-theta1, p_hip)
            v4   = np.append(v_hip_tgt, 1.0)
            vhip = (T1 @ v4)[:3]           # vector objetivo proyectado en el marco cadera
        
            v_seg=vhip-p_thigh

            d    = self._dist_xyz(v_seg)

             # Ley de cosenos
             # phi_a: ángulo interno en el joint del muslo; phi_b: ángulo en el joint de la pierna
            phi_a = self._clip_acos((l1**2 + d**2 - l2**2) / (2*l1*d))
            phi_b = self._clip_acos((l1**2 + l2**2 - d**2) / (2*l1*l2))
            #print(leg)            
                         

             # Ángulo polar en plano (Y,Z) del eslabón hacia el objetivo proyectado
            ang_abd = math.atan(float(v_seg[1])/ float(v_seg[2]))

            # Convención de tu derivación:
            theta2 = math.pi/2 - ang_abd - phi_a - off1
            theta3 = (off1 - off2) - phi_b

            ang[leg] = [theta1, theta2, theta3]
        return ang

