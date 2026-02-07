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


class RobotVisualizationMarkers:
    """
    Visualizador unificado:
    - Pies objetivo (4 esferas)
    - Centro de Masa (1 esfera)

    Usa un solo MarkerArray y namespaces distintos
    para control por capas en RViz2.
    """

    _LEG_IDS = {
        "back_iz": 0,
        "back_de": 1,
        "ade_iz":  2,
        "ade_de":  3,
    }

    _LEG_COLORS = {
        "back_iz": (1.0, 0.0, 0.0),
        "back_de": (0.0, 1.0, 0.0),
        "ade_iz":  (0.0, 0.0, 1.0),
        "ade_de":  (1.0, 1.0, 0.0),
    }

    def __init__(
        self,
        node: Node,
        frame_id: str = "base_link",
        foot_scale: float = 0.02,
        com_scale: float = 0.03,
        topic: str = "/robot_markers"
    ):
        self._node = node
        self._frame_id = frame_id

        qos_profile = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )

        self._pub = node.create_publisher(MarkerArray, topic, qos_profile)

        self._marker_array = MarkerArray()
        self._foot_markers = {}

        # --------------------------------------------------
        # Marcadores de pies
        # --------------------------------------------------
        for leg, mid in self._LEG_IDS.items():
            m = Marker()
            m.header.frame_id = self._frame_id
            m.ns = "foot_targets"
            m.id = mid
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0

            m.scale.x = foot_scale
            m.scale.y = foot_scale
            m.scale.z = foot_scale

            r, g, b = self._LEG_COLORS[leg]
            m.color.r = r
            m.color.g = g
            m.color.b = b
            m.color.a = 1.0

            m.lifetime.sec = 0
            m.lifetime.nanosec = 0

            self._foot_markers[leg] = m
            self._marker_array.markers.append(m)

        # --------------------------------------------------
        # Marcador de Centro de Masa
        # --------------------------------------------------
        self._com_marker = Marker()
        self._com_marker.header.frame_id = self._frame_id
        self._com_marker.ns = "center_of_mass"
        self._com_marker.id = 4  # id separado
        self._com_marker.type = Marker.SPHERE
        self._com_marker.action = Marker.ADD
        self._com_marker.pose.orientation.w = 1.0

        self._com_marker.scale.x = com_scale
        self._com_marker.scale.y = com_scale
        self._com_marker.scale.z = com_scale

        # Magenta
        self._com_marker.color.r = 1.0
        self._com_marker.color.g = 0.0
        self._com_marker.color.b = 1.0
        self._com_marker.color.a = 1.0

        self._com_marker.lifetime.sec = 0
        self._com_marker.lifetime.nanosec = 0

        self._marker_array.markers.append(self._com_marker)

    # ==================================================
    # API pública
    # ==================================================

    def publish_feet(self, feet: dict[str, np.ndarray]) -> None:
        if not feet:
            return

        stamp = self._node.get_clock().now().to_msg()

        for leg, p in feet.items():
            m = self._foot_markers.get(leg)
            if m is None:
                continue
            m.header.stamp = stamp
            m.pose.position.x = float(p[0])
            m.pose.position.y = float(p[1])
            m.pose.position.z = float(p[2])

        self._pub.publish(self._marker_array)

    def publish_com(self, com: np.ndarray) -> None:
        if com is None or len(com) != 3:
            return

        stamp = self._node.get_clock().now().to_msg()
        self._com_marker.header.stamp = stamp

        self._com_marker.pose.position.x = float(com[0])
        self._com_marker.pose.position.y = float(com[1])
        self._com_marker.pose.position.z = float(com[2])

        self._pub.publish(self._marker_array)
