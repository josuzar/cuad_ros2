#!/usr/bin/env python3
"""
Publicador genérico de Markers para RViz2.

Clase independiente:
- No conoce FK
- No conoce URDF
- No conoce joints
- Publica markers uno a uno
"""

from visualization_msgs.msg import Marker


class MarkerPublisher:
    """
    Publica markers genéricos en RViz2.
    """

    def __init__(
        self,
        node,
        topic: str = "/markers",
        frame_id: str = "base_link",
        scale: float = 0.01
    ):
        self._node = node
        self._frame_id = frame_id
        self._scale = scale
        self._pub = node.create_publisher(Marker, topic, 10)

    def publish_sphere(
        self,
        position,
        marker_id: int,
        color=(1.0, 0.0, 0.0),
        ns: str = "default"
    ):


        m = Marker()
        m.header.frame_id = self._frame_id
        m.header.stamp = self._node.get_clock().now().to_msg()

        m.ns = ns
        m.id = marker_id
        m.type = Marker.SPHERE
        m.action = Marker.ADD

        m.scale.x = self._scale
        m.scale.y = self._scale
        m.scale.z = self._scale

        m.color.r = float(color[0])
        m.color.g = float(color[1])
        m.color.b = float(color[2])
        m.color.a = 1.0

        m.pose.position.x = float(position[0])
        m.pose.position.y = float(position[1])
        m.pose.position.z = float(position[2])
        m.pose.orientation.w = 1.0

        self._pub.publish(m)
