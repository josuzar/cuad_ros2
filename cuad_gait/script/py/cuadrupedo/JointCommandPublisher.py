#!/usr/bin/env python3
import numpy as np
import math
from rclpy.node import Node
import rclpy

from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class JointCommandPublisher:
    """
    Publicador desacoplado. Recibe {leg:[θ1,θ2,θ3]} y publica JointTrajectory.
    Soporta interpolación simple en N pasos para suavidad.
    """

    def __init__(self, node: rclpy.node.Node,
                       legs_joints: dict[str, list[str]],
                       topic: str = "/joint_group_effort_controller/joint_trajectory",
                       dt_s: float = 0.005,
                       leg_order: list[str] = None,
                       n_interp: int = 1):
        self._node = node
        self._pub  = node.create_publisher(JointTrajectory, topic, 10)
        self.dt_s  = float(dt_s)
        self.n_interp = max(1, int(n_interp))

        self.leg_order = leg_order or ['back_iz','back_de','ade_iz','ade_de']
        # Nombres de juntas: toma 3 primeras por pierna (la 4ª suele ser punto “foot/end”)
        self.joint_names = []
        for leg in self.leg_order:
            if leg in legs_joints:
                self.joint_names += legs_joints[leg][:3]
        self._last_flat = None

    def publish(self, angles: dict[str, list[float]]) -> None:
        if not angles:
            return
        # aplanar en el orden de juntas
        flat = []
        for leg in self.leg_order:
            flat += angles.get(leg, [0.0, 0.0, 0.0])
        msg = JointTrajectory()
        # msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec = 0
        
        msg.joint_names  = self.joint_names
        last = self._last_flat or flat
        for i in range(1, self.n_interp+1):
            alpha = i/float(self.n_interp)
            interp = [lv + (fv - lv)*alpha for lv, fv in zip(last, flat)]
            pt = JointTrajectoryPoint()
            pt.positions = interp
            pt.time_from_start.sec = 0
            pt.time_from_start.nanosec = int(self.dt_s * i * 1e9)
            msg.points.append(pt)
        self._pub.publish(msg)
        self._last_flat = flat