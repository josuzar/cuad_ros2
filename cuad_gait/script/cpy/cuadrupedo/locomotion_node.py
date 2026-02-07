#!/usr/bin/env python3
from __future__ import annotations
import rclpy
from rclpy.node import Node
from enum import Enum
from rcl_interfaces.msg import SetParametersResult
from std_srvs.srv import SetBool

from planning.sim_time_monitor import SimTimeMonitor
from planning.gait_phase_trot import GaitPhaseTrot
from planning.trajectory_trot import TrajectoryTrot

from cuadrupedo.quadruped_model import QuadrupedModel
from control.JointCommandPublisher import JointCommandPublisher
from visualizar.FootTargetsMarker import FootTargetsMarker
from visualizar.visualizar_com import CenterOfMassMarker
from visualizar.robot_visualization_markers import RobotVisualizationMarkers


from rclpy.parameter import Parameter



class RobotState(Enum):
    STAND = 0
    TROT = 1


class LocomotionNode(Node):

    def __init__(self):
        super().__init__("locomotion_node")
         # ✅ activar sim time (sin declarar)
        self.set_parameters([
            Parameter(
                "use_sim_time",
                Parameter.Type.BOOL,
                True
            )
        ])
        # ----------------------------
        # Parámetros ROS
        # ----------------------------
        self.declare_parameter("z_pie", -0.2317)
        self.declare_parameter("cmd_dt", 0.012)
        self.declare_parameter("cmd_interp", 3)
        self.declare_parameter("loop_dt", 0.02)
        self.declare_parameter("T", 0.6)
        self.declare_parameter("tb", 0.4)
        self.declare_parameter("D", 0.06)
        self.declare_parameter("As", 0.1)
        self.declare_parameter("Ab", 0.0)

        # ----------------------------
        # Modelo (sin ROS)
        # ----------------------------
        self.model = QuadrupedModel()

        # 🔑 sincronización inicial con parámetros ROS
        self.model.set_z_pie(
            float(self.get_parameter("z_pie").value)
        )  # le da los ángulos a la variable self.pies_home (ángulos)

        # ----------------------------
        # Planeamiento
        # ----------------------------
        self.phase = GaitPhaseTrot(
            T=float(self.get_parameter("T").value),
            tb=float(self.get_parameter("tb").value)
        )

        self.traj = TrajectoryTrot(
            gait_phase=self.phase,
            D=float(self.get_parameter("D").value),
            As=float(self.get_parameter("As").value),
            Ab=float(self.get_parameter("Ab").value),
            axis_fwd=1,
            axis_up=2
        )

        # ----------------------------
        # Publicador
        # ----------------------------
        self.cmd_pub = JointCommandPublisher(
            self,
            self.model.joints_map,
            topic="/joint_group_effort_controller/joint_trajectory",
            dt_s=float(self.get_parameter("cmd_dt").value),
            n_interp=int(self.get_parameter("cmd_interp").value)
        )

        # ----------------------------
        # Visualizador
        # ----------------------------       

        self.viz = RobotVisualizationMarkers(
            node=self,
            frame_id="base_link",
            topic="/robot_markers"
        )           
          
        # ----------------------------
        # Tiempo simulado
        # ----------------------------
        self.sim = SimTimeMonitor(self)

        # ----------------------------
        # Estado
        # ----------------------------
        self.state = RobotState.TROT

        # Servicio start / stop
        self.srv = self.create_service(
            SetBool, "trot_enable", self._on_trot_enable
        )

        # Callback de parámetros
        self.add_on_set_parameters_callback(self._on_param_change)

        # Timer
        loop_dt = float(self.get_parameter("loop_dt").value)  # 0.02
        self.timer = self.create_timer(loop_dt, self._loop)

        # Arranque: HOME
        if self.model.angulos_home:
            self.cmd_pub.publish(self.model.angulos_home)

        self.get_logger().info("LocomotionNode listo. Estado: STAND.")

    # =========================================================

    def _on_param_change(self, params):
        for p in params:
            if p.name == "z_pie":
                z = float(p.value)
                self.get_logger().info(f"z_pie → {z:.3f}")
                self.model.set_z_pie(z)

            elif p.name == "T":
                self.phase.set_params(T=float(p.value))

            elif p.name == "tb":
                self.phase.set_params(tb=float(p.value))

            elif p.name == "D":
                self.traj.D = float(p.value)

            elif p.name == "As":
                self.traj.As = float(p.value)

            elif p.name == "Ab":
                self.traj.Ab = float(p.value)

        # Si está en STAND, re-publica HOME
        if self.state == RobotState.STAND and self.model.angulos_home:
            self.cmd_pub.publish(self.model.angulos_home)

        return SetParametersResult(successful=True)

    # =========================================================

    def _on_trot_enable(self, request, response):
        if request.data:
            self.state = RobotState.TROT
            self.sim.reset()
            response.success = True
            response.message = "TROT habilitado."
        else:
            self.state = RobotState.STAND
            response.success = True
            response.message = "STAND habilitado."
        return response

    # =========================================================

    def _loop(self):
        t_sim = self.sim.tick()

        if t_sim is None:

            return

        if self.state != RobotState.TROT:
            return

        pies_obj = self.traj.get_targets(self.model.pies_home, t_sim)
        ang = self.model.ik_quad.solve(pies_obj)
               
        if ang:
            # Visualización de terminales de pie (targets)
            self.viz.publish_feet(pies_obj)
            #Publica la coordenadas del centro de masa
            self.viz.publish_com(self.model.centro_masa.compute(ang))          
            self.cmd_pub.publish(ang)


def main():
    rclpy.init()
    node = LocomotionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()