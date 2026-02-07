#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import TransformStamped

class TFReader(Node):
    def __init__(self):
        super().__init__('tf_reader')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(0.01, self.read_tf)

    def read_tf(self):
        try:
            trans: TransformStamped = self.tf_buffer.lookup_transform(
                'base_link', 'brazo_back_de_final', rclpy.time.Time())
            t = trans.transform.translation
            self.get_logger().info(f"Relative Position: x={t.x}, y={t.y}, z={t.z}")
        except Exception as e:
            self.get_logger().warn(f"No se encontró la transformación: {e}")

def main():
    rclpy.init()
    node = TFReader()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
