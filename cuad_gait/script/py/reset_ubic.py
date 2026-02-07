#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import DeleteEntity, SpawnEntity
import os

class RespawnCuadDog(Node):
    def __init__(self):
        super().__init__('respawn_cuad_dog')

        # Cliente para borrar
        self.cli_del = self.create_client(DeleteEntity, '/delete_entity')
        while not self.cli_del.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('⏳ Esperando /delete_entity ...')

        # Cliente para spawnear
        self.cli_spawn = self.create_client(SpawnEntity, '/spawn_entity')
        while not self.cli_spawn.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('⏳ Esperando /spawn_entity ...')

        # 1) Borrar el robot si ya existe
        del_req = DeleteEntity.Request()
        del_req.name = "Cuad_dog"   # nombre en Gazebo
        future = self.cli_del.call_async(del_req)
        future.add_done_callback(self.after_delete)

    def after_delete(self, future):
        # 2) Spawnear de nuevo en (0,0,0)
        urdf_path = os.path.expanduser(
            "~/jonet_ws/src/cuad_description/description/urdf/descripcion_robot.urdf"
        )
        with open(urdf_path, 'r') as f:
            xml_string = f.read()

        spawn_req = SpawnEntity.Request()
        spawn_req.name = "Cuad_dog"
        spawn_req.xml = xml_string
        spawn_req.robot_namespace = ""
        spawn_req.initial_pose.position.x = 0.0
        spawn_req.initial_pose.position.y = 0.0
        spawn_req.initial_pose.position.z = 0.0
        spawn_req.initial_pose.orientation.w = 1.0

        self.cli_spawn.call_async(spawn_req)
        self.get_logger().info("✅ Cuad_dog reposicionado en (0,0,0, rpy=0,0,0)")

def main(args=None):
    rclpy.init(args=args)
    node = RespawnCuadDog()
    rclpy.spin_once(node, timeout_sec=3)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
