#!/usr/bin/env python3
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
import numpy as np

class CoMTrajectoryMarker:
    """
    Traza la curva histórica de la proyección del CoM sobre el suelo (Z=0).
    Publica un LINE_STRIP en el marco mundo (odom).
    """

    def __init__(self, node,
                 frame_id="odom",
                 topic="com_ground_trajectory",
                 max_points=2000):
        self._node = node
        self._frame = frame_id
        self._pub = node.create_publisher(Marker, topic, 10)

        self._pts = []
        self._max = max_points

        self._marker = Marker()
        self._marker.ns = "com_ground_path"
        self._marker.id = 0
        self._marker.type = Marker.LINE_STRIP
        self._marker.action = Marker.ADD
        self._marker.scale.x = 0.001
        self._marker.color.r = 0.0
        self._marker.color.g = 0.8
        self._marker.color.b = 1.0
        self._marker.color.a = 1.0
        self._marker.pose.orientation.w = 1.0

    def update(self, p_gnd: np.ndarray):
        """
        p_gnd: np.array([x, y, 0]) en marco mundo
        """
        pt = Point()
        pt.x, pt.y, pt.z = float(p_gnd[0]), float(p_gnd[1]), float(p_gnd[2])
        self._pts.append(pt)

        if len(self._pts) > self._max:
            self._pts.pop(0)

        self._marker.header.frame_id = self._frame
        self._marker.header.stamp = self._node.get_clock().now().to_msg()
        self._marker.points = self._pts

        self._pub.publish(self._marker)
