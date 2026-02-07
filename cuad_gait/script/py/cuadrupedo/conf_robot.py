#!/usr/bin/env python3
from typing import Dict, List
from ament_index_python.packages import get_package_share_directory
import os
import yaml

class RobotConfig:
    """
    Carga únicamente la configuración estática de joints y links desde YAML.
    """
    def __init__(self, pkg: str, file_joints: str, file_links: str):
        base_path = get_package_share_directory(pkg)

        path_joints = os.path.join(base_path, "config", file_joints)
        path_links  = os.path.join(base_path, "config", file_links)

        with open(path_joints, 'r') as f:
            data_j = yaml.safe_load(f)
        with open(path_links, 'r') as f:
            data_l = yaml.safe_load(f)

        self.joints_map = data_j['ros_parameters']['joints_map']
        self.links_map  = data_l['ros_parameters']['links_map']
        print("mapa de joint",self.joints_map)

    def get_legs_joints(self) -> Dict[str, List[str]]:
        return self.joints_map

    def get_links_map(self) -> Dict[str, List[str]]:
        return self.links_map
