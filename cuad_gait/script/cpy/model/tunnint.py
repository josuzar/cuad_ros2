#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter, ParameterValue, SetParametersResult


JOINTS = [
    "torso_cadera_back_iz", "cadera_antebrazo_back_iz", "antebrazo_brazo_back_iz",
    "torso_cadera_back_de", "cadera_antebrazo_back_de", "antebrazo_brazo_back_de",
    "torso_cadera_ade_iz",  "cadera_antebrazo_ade_iz",  "antebrazo_brazo_ade_iz",
    "torso_cadera_ade_de",  "cadera_antebrazo_ade_de",  "antebrazo_brazo_ade_de",
]

CTRL_NODE = "/joint_group_effort_controller"


class GainPTuner(Node):

    def __init__(self):
        super().__init__("gain_p_tuner")

        # Parámetro expuesto
        self.declare_parameter("gain_p", 80.0)

        # Cliente NO atómico (igual que ros2 param set)
        self.cli = self.create_client(
            SetParameters,
            f"{CTRL_NODE}/set_parameters"
        )

        self.cli.wait_for_service()

        self.add_on_set_parameters_callback(self._on_change)

        self.get_logger().info("✅ Gain P tuner simple listo (sin stop)")

    def _on_change(self, params):
        for p in params:
            if p.name == "gain_p":
                self._apply_gain_p(p.value)

        return SetParametersResult(successful=True)

    def _apply_gain_p(self, value):
        self.get_logger().info(f"🛠️ Cambiando gain_p = {value}")

        for j in JOINTS:
            param = Parameter()
            param.name = f"gains.{j}.p"
            param.value = ParameterValue(double_value=float(value))

            req = SetParameters.Request()
            req.parameters = [param]

            # Igual que una línea del for
            self.cli.call(req)

        self.get_logger().info("✅ gain_p aplicado a todas las articulaciones")


def main():
    rclpy.init()
    node = GainPTuner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()