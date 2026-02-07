#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry

import math

# --- Clases propias ---
from cuadrupedo.timesimulacion import SimTimeMonitor
from cuadrupedo.conf_robot import RobotConfig
from cuadrupedo.urdf_loader import URDFLoader
from cuadrupedo.procesa_angulos import ProcesadorDeAngulos
from cuadrupedo.JointCommandPublisher import JointCommandPublisher
from cuadrupedo.GeneradorTrayectoria import GeneradorTrayectoria
from cuadrupedo.InverseKinematicsLegged import InverseKinematicsLegged
from cuadrupedo.FootTargetsMarker import FootTargetsMarker
from cuadrupedo.SupportLineMarker import SupportLineMarker
from cuadrupedo.URDFInertials import URDFInertials
from cuadrupedo.CoMProjectorExact import CoMProjector


class DirectKinematicsNode(Node):

    def __init__(self):
        super().__init__('node_marcha')

        # --- Tiempo simulado ---

        self.set_parameters([
            Parameter('use_sim_time', Parameter.Type.BOOL, True)
        ])
        # --- Parámetros de marcha ---
        self.declare_parameter('T', 1.0)
        self.declare_parameter('tb', 0.5)
        self.declare_parameter('As', 0.05)
        self.declare_parameter('Ab', 0.0)
        self.declare_parameter('D', 0.0)

        # --- Control de actitud ---
        self.declare_parameter('att_enable', True)
        self.declare_parameter('k_roll', 0.08)
        self.declare_parameter('k_pitch', 0.08)
        self.declare_parameter('dz_max', 0.03)

        # --- Clasificación de piernas ---
        self._legs_left  = {'ade_iz', 'back_iz'}
        self._legs_right = {'ade_de', 'back_de'}
        self._legs_front = {'ade_iz', 'ade_de'}
        self._legs_back  = {'back_iz', 'back_de'}

        # --- Subscripciones ---
        self.pose_torso = None
        self.create_subscription(Odometry, '/odom', self._cb_odom, 10)

        # --- Configuración del robot ---
        self.config = RobotConfig("cuad_gait", "joints_maps.yaml", "links_maps_2.yaml")
        self.joints_map = self.config.get_legs_joints()

        self.urdf = URDFLoader(
            pkg='cuad_description',
            urdf_file='descripcion_robot.urdf',
            joints_map=self.joints_map
        )

        self.procesador = ProcesadorDeAngulos(
            node=self,
            joint_origins=self.urdf.joint_origins,
            legs_joints=self.joints_map
        )

        self.sim_tiempo = SimTimeMonitor(self)
        self.create_subscription(JointState, '/joint_states', self.procesador._callback, 10)

        # --- Trayectoria ---
        self.trayectoria = GeneradorTrayectoria(
            self.procesador,
            self.sim_tiempo,
            periodo=1.0,
            tb=0.5,
            D=0.0,
            As=0.05,
            Ab=0.0,
            axis_fwd=1,
            axis_up=2
        )

        # --- IK y publicación ---
        self.ik = InverseKinematicsLegged(
            self.joints_map,
            self.urdf.joint_origins,
            self.urdf.link_offsets
        )

        self.marker_pub = FootTargetsMarker(self, frame_id="base_link", scale=0.02)
        self.support_line = SupportLineMarker(self, frame_id="base_link")

        self.pub_cmd = JointCommandPublisher(
            self,
            self.joints_map,
            topic="/joint_group_effort_controller/joint_trajectory",
            dt_s=0.02,
            n_interp=3
        )

        # --- CoM ---
        self.urdf_inert = URDFInertials(pkg='cuad_description',
                                       urdf_file='descripcion_robot_inercia_despreciable.urdf')

        self.comproj = CoMProjector(
            node=self,
            procesador=self.procesador,
            generador_tray=self.trayectoria,
            urdf_inert=self.urdf_inert,
            joints_map=self.joints_map,
            joint_origins=self.urdf.joint_origins,
            axis_up_body=2,
            axis_up_world=2,
            frame_base="base_link",
            frame_world="odom",
            topic_full="/visualization_marker_array_com_full"
        )

        # --- Control a baja frecuencia ---
        self._att_last_t = 0.0

        # --- Timer ---
        self.create_timer(0.005, self.loop_marcha)

    # -------------------------
    @staticmethod
    def _quat_to_rpy(q):
        x, y, z, w = q.x, q.y, q.z, q.w
        roll = math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
        pitch = math.asin(max(-1.0, min(1.0, 2*(w*y - z*x))))
        yaw = math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
        return roll, pitch, yaw

    def _cb_odom(self, msg):
        self.pose_torso = msg.pose.pose

    # -------------------------
    def loop_marcha(self):

        self.sim_tiempo.tick()
        t = self.sim_tiempo._t_last_s
        if t is None:
            return

        # Parámetros de marcha
        self.trayectoria.periodo = self.get_parameter('T').value
        self.trayectoria.tb = self.get_parameter('tb').value
        self.trayectoria.As = self.get_parameter('As').value
        self.trayectoria.Ab = self.get_parameter('Ab').value
        self.trayectoria.D = self.get_parameter('D').value

        # Estado actual
        self.procesador.actualizar_estado_actual()
        if not self.procesador.initial_positions:
            return

        objetivos = self.trayectoria.get_target_positions()
        if not objetivos:
            return

        stance = self.trayectoria.legs_in_support(t)
        all_legs = set(self.joints_map.keys())
        swing = list(all_legs - set(stance))

        # --- CONTROL DE ACTITUD (10 Hz) ---
        if (self.get_parameter('att_enable').value and
            self.pose_torso is not None and
            len(stance) == 2 and
            (t - self._att_last_t) > 0.1):

            self._att_last_t = t

            roll, pitch, _ = self._quat_to_rpy(self.pose_torso.orientation)
            e_roll, e_pitch = -roll, -pitch

            k_r = self.get_parameter('k_roll').value
            k_p = self.get_parameter('k_pitch').value
            dz_max = self.get_parameter('dz_max').value

            for leg in all_legs:
                dz = 0.0
                if leg in self._legs_left:  dz += k_r * e_roll
                if leg in self._legs_right: dz -= k_r * e_roll
                if leg in self._legs_back:  dz += k_p * e_pitch
                if leg in self._legs_front: dz -= k_p * e_pitch

                dz = max(-dz_max, min(dz_max, dz))

                if leg in stance:
                    objetivos[leg][self.trayectoria.axis_up] += 0.3 * dz
                else:
                    objetivos[leg][self.trayectoria.axis_up] += 1.0 * dz

        # Visualización
        self.marker_pub.publish_targets(objetivos)

        if len(stance) == 2:
            p1 = self.procesador.positions[stance[0]][3]
            p2 = self.procesador.positions[stance[1]][3]
            self.support_line.publish(p1, p2)

        # IK + comandos
        ang = self.ik.solve(objetivos)
        if ang:
            self.pub_cmd.publish(ang)

        # CoM
        if self.pose_torso:
            self.comproj.publish(t, self.pose_torso)


def main():
    rclpy.init()
    node = DirectKinematicsNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
