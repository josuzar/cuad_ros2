#!/usr/bin/env python3
import os, numpy as np, xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory

class URDFInertials:
    """
    Extrae del URDF:
      - inertials[link] = {"m": masa, "com": np.array([x,y,z]), "rpy": np.array([r,p,y])}
      - joint_parent[j], joint_child[j]
      - base_link (heurística)
    """
    def __init__(self, pkg: str, urdf_file: str):
        path = os.path.join(get_package_share_directory(pkg), "description/urdf", urdf_file)
        tree = ET.parse(path); root = tree.getroot()

        self.inertials = {}
        for l in root.findall('link'):
            name = l.get('name')
            ini = l.find('inertial')
            if ini is None: 
                continue
            m = float(ini.find('mass').get('value'))
            org = ini.find('origin')
            xyz = np.fromstring(org.get('xyz', '0 0 0'), sep=' ') if org is not None else np.zeros(3)
            rpy = np.fromstring(org.get('rpy', '0 0 0'), sep=' ') if org is not None else np.zeros(3)
            self.inertials[name] = {"m": m, "com": xyz, "rpy": rpy}

        self.joint_parent, self.joint_child = {}, {}
        for j in root.findall('joint'):
            name = j.get('name')
            self.joint_parent[name] = j.find('parent').get('link')
            self.joint_child[name]  = j.find('child').get('link')

        # base_link heurística
        candidates_parent = set(self.joint_parent.values())
        children = set(self.joint_child.values())
        roots = list(candidates_parent - children)
        self.base_link = None
        if roots:
            self.base_link = roots[0]
        if 'base_link' in self.inertials:
            self.base_link = 'base_link'
        elif self.base_link is None and len(self.inertials):
            # si no hay claro, toma el más masivo
            self.base_link = max(self.inertials.items(), key=lambda kv: kv[1]['m'])[0]
