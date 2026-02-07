#!/usr/bin/env python3
import numpy as np
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    QoSReliabilityPolicy,
    QoSHistoryPolicy,
    QoSDurabilityPolicy
)

from visualization_msgs.msg import Marker, MarkerArray


class CenterOfMassMarker:
    """
    Publica el Centro de Masa (CoM) del robot como una esfera en RViz2.
    Usa MarkerArray para consistencia con otros visualizadores.
    """

    def __init__(
        self,
        node: Node,
        frame_id: str = "base_link",
        scale: float = 0.03,
        topic: str = "/center_of_mass"
    ):
        self._node = node
        self._frame_id = frame_id

        qos_profile = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )

        self._pub = node.create_publisher(MarkerArray, topic, qos_profile)

        # ---------- Marker único ----------
        self._marker = Marker()
        self._marker.header.frame_id = self._frame_id
        self._marker.ns = "center_of_mass"
        self._marker.id = 0
        self._marker.type = Marker.SPHERE
        self._marker.action = Marker.ADD
        self._marker.pose.orientation.w = 1.0

        self._marker.scale.x = scale
        self._marker.scale.y = scale
        self._marker.scale.z = scale

        # Color magenta (CoM)
        self._marker.color.r = 1.0
        self._marker.color.g = 0.0
        self._marker.color.b = 1.0
        self._marker.color.a = 1.0

        self._marker.lifetime.sec = 0
        self._marker.lifetime.nanosec = 0

        self._marker_array = MarkerArray()
        self._marker_array.markers.append(self._marker)

    # --------------------------------------------------

    def publish(self, com: np.ndarray) -> None:
        """
        Publica el centro de masa.

        Parámetros
        ----------
        com : np.ndarray (3,)
            Posición [x, y, z] del CoM en el marco base_link.
        """
        if com is None or len(com) != 3:
            return

        stamp = self._node.get_clock().now().to_msg()
        self._marker.header.stamp = stamp

        self._marker.pose.position.x = float(com[0])
        self._marker.pose.position.y = float(com[1])
        self._marker.pose.position.z = float(com[2])

        self._pub.publish(self._marker_array)
