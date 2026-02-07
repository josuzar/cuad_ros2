
#!/usr/bin/env python3
from ament_index_python.packages import get_package_share_directory
import os
import numpy as np
import xml.etree.ElementTree as ET
import math


class URDFLoader:
    """
    Parsea el URDF para extraer:
      • joint_origins: origen xyz de cada articulación. En su posición inicial configurada desde el Solidwork
      • link_offsets: ángulos y longitudes de eslabones por pierna.
    """
    def __init__(self, pkg: str, urdf_file: str, joints_map: dict[str, list[str]]):
        path = os.path.join(
            get_package_share_directory(pkg),
            "description/urdf",
            urdf_file
        )
        self.joint_origins = self._load_origins(path) 
        print("Origenes puntos: ", self.joint_origins)
        self.link_offsets  = self._compute_offsets(joints_map)
        
    def _load_origins(self, urdf_path: str) -> dict[str, np.ndarray]:
        tree = ET.parse(urdf_path)
        root = tree.getroot()
        origins = {}
        for j in root.findall('joint'):
            name   = j.get('name')
            xyz    = j.find('origin').get('xyz', '0 0 0')
            origins[name] = np.fromstring(xyz, sep=' ')
            print("origines: ")
            print(origins)
        return origins

    def _compute_offsets(self, joints_map: dict[str, list[str]]
                        ) -> dict[str, list[float]]:
        offsets = {}
        # for leg, js in joints_map.items():
        for leg in joints_map.keys():
            js=joints_map[leg] 
            p_0=self.joint_origins[js[0]]
            p0 = self.joint_origins[js[1]]  # joint_cadera
            p1 = self.joint_origins[js[2]]  # joint_antebrazo
            p2 = self.joint_origins[js[3]]  # joint_brazo
            θ1 = math.atan(p1[2]/ p1[1])
            θ2 = math.atan(p2[2]/ p2[1])
            l0 = np.linalg.norm(p0)            
            l1 = np.linalg.norm(p1)
            l2 = np.linalg.norm(p2)
            offsets[leg] = [θ1, θ2, l1, l2, l0]
        return offsets
