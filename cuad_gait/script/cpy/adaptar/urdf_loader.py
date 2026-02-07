#!/usr/bin/env python3
from ament_index_python.packages import get_package_share_directory
import os
import numpy as np
import xml.etree.ElementTree as ET
import math


class URDFLoader:
    """
    Parsea el URDF para extraer:
      • listado_vector_final_joints: origen xyz de cada articulación. En su posición inicial configurada desde el Solidwork
      • link_offsets: ángulos y longitudes de eslabones por pierna.
    """
    def __init__(self, pkg: str, urdf_file: str, joints_map: dict[str, list[str]]):
        self.joints_map=joints_map
        path = os.path.join(
                                get_package_share_directory(pkg),
                                "description/urdf",
                                urdf_file
                            )
        self.listado_vector_final_joints = self.vectores_de_uniones(path) 
        self.link_offsets  = self.Calculo_offset_urdf(joints_map)
        # --- NUEVO / COMPLETO ---
        self.inertials, self.joint_parent, self.joint_child, self.base_link = \
            self._parse_inertials_and_joints(path)        
        
    def vectores_de_uniones(self, urdf_path: str) -> dict[str, np.ndarray]:  # Vectores que inician en el parent y finalizan en el child de un joint.
        tree = ET.parse(urdf_path)
        root = tree.getroot()
        origins = {}
        for j in root.findall('joint'):
            name   = j.get('name')
            xyz    = j.find('origin').get('xyz', '0 0 0')
            origins[name] = np.fromstring(xyz, sep=' ')
        return origins

    def Calculo_offset_urdf(self, joints_map: dict[str, list[str]]
                        ) -> dict[str, list[float]]:
        offsets = {}
        # for leg, js in joints_map.items():
        for leg in joints_map.keys():
            js=joints_map[leg] 
            p_0=self.listado_vector_final_joints[js[0]]   #Vctor va del centro del torso y termina donnde inicia la cadera.
            p0 = self.listado_vector_final_joints[js[1]]  #Vector joint_cadera (inicia en la cadera y termina donde inicia el antebrazo)
            p1 = self.listado_vector_final_joints[js[2]]  #Vector joint_antebrazo (inicia en el antebrazo y termina donde inicia el brazo)
            p2 = self.listado_vector_final_joints[js[3]]  #Vector joint_brazo (inicia donde comienza el brazo y termina donde inicia el pie final)
            θ1 = math.atan(p1[2]/ p1[1])
            θ1=math.atan2(p1[2],p1[1])
            θ2 = math.atan(p2[2]/ p2[1])
            θ2=math.atan2(p2[2],p2[1])
            l0 = np.linalg.norm(p0)            
            l1 = np.linalg.norm(p1)
            l2 = np.linalg.norm(p2)
            offsets[leg] = [θ1, θ2, l1, l2, l0]
        return offsets

    def obtiene_origen_de_un_joint(self, joint_name):
        if joint_name in self.listado_vector_final_joints:
            return self.listado_vector_final_joints[joint_name]
        else:
            raise ValueError(f"Joint {joint_name} no encontrado")

    def extract_leg_parameters(self, union_eslabones ):
        """
        hip, knee, ankle: nombres de joints según URDF
        """

        vector = self.obtiene_origen_de_un_joint(union_eslabones) #Vector que nace en el padre y finaliza en el hijo.
        l1 = np.linalg.norm(vector)  #Longitud del vector. anterior

        return {
            "vector": vector,
            "longitud": l1,
        }
        
        
        

    def _parse_inertials_and_joints(self, urdf_path: str):
            tree = ET.parse(urdf_path)
            root = tree.getroot()

            inertials = {}
            for l in root.findall("link"):
                name = l.get("name")
                ini = l.find("inertial")
                if ini is None:
                    continue

                m_tag = ini.find("mass")
                if m_tag is None:
                    continue
                m = float(m_tag.get("value", "0"))

                org = ini.find("origin")
                xyz = np.fromstring(org.get("xyz", "0 0 0"), sep=" ") if org is not None else np.zeros(3)
                rpy = np.fromstring(org.get("rpy", "0 0 0"), sep=" ") if org is not None else np.zeros(3)

                inertials[name] = {"m": m, "com": xyz, "rpy": rpy}

            joint_parent= {}
            joint_child ={}
            
            for j in root.findall("joint"):
                jname = j.get("name")
                p = j.find("parent")
                c = j.find("child")
                if p is None or c is None:
                    continue
                joint_parent[jname] = p.get("link")
                joint_child[jname]  = c.get("link")

            # --- base_link heurística ---
            candidates_parent = set(joint_parent.values())
            children = set(joint_child.values())
            roots = list(candidates_parent - children)

            base_link = None
            if roots:
                base_link = roots[0]
            if "base_link" in inertials:
                base_link = "base_link"
            elif base_link is None and len(inertials):
                base_link = max(inertials.items(), key=lambda kv: kv[1]["m"])[0]

            return inertials, joint_parent, joint_child, base_link