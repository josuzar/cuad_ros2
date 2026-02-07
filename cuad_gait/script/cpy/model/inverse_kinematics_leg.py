#!/usr/bin/env python3
from __future__ import annotations
import math
import numpy as np
from typing import Dict, List
from model.geometria_robot import GeometriaRobot
from model.transformaciones import Transformaciones


class InverseKinematicsLegged:


    def __init__(self,
                 legs_joints: Dict[str, List[str]],
                 joint_origins: Dict[str, np.ndarray],
                 link_offsets: Dict[str, List[float]]):
        self.legs_joints = legs_joints
        self.joint_origins = joint_origins
        self.link_offsets = link_offsets


        
    def pierna(self, leg: str, target: np.ndarray) -> dict:
        # --- Normalizar entrada ---
        target = np.asarray(target, dtype=float)

        # --- Validaciones geométricas ---
        if target.shape != (3,):
            return {}
        if not self.joint_origins or not self.link_offsets or not self.legs_joints:
            return {}     
        n = 1 if "iz" in leg  else 2
        angulos_leg:List[float] = {}
        
        Ang_Ofset=self.link_offsets[leg][0]
        Ang_1fset=self.link_offsets[leg][1]
        l1=self.link_offsets[leg][2]
        l2=self.link_offsets[leg][3]
        

        
        
        p_hip= self.joint_origins[self.legs_joints[leg][0]]
        p_thip= self.joint_origins[self.legs_joints[leg][1]]
        print("Impresion vector cadera:", p_thip)
        VecInicioCaderaAlTarget=target-p_hip
        dxz = GeometriaRobot.distancia_xz(np.zeros(3), VecInicioCaderaAlTarget)
        l0=GeometriaRobot.distancia_xz(np.zeros(3), p_thip)
        beta=math.acos(l0/dxz)
        alfa=math.atan2(VecInicioCaderaAlTarget[2],((-1)**n)*VecInicioCaderaAlTarget[0])
        theta1=((-1)**(n+1))*(beta+alfa)
        
        T=Transformaciones.Ty(-theta1,np.zeros(3))
        
        vec_proyec=Transformaciones.aplicar(T,VecInicioCaderaAlTarget)-p_thip
        print("Vector proyectado: ", vec_proyec)
        print("Vector sin proyectado: ", VecInicioCaderaAlTarget)
        
        
        atan_vector_proyec=math.atan2(vec_proyec[2],vec_proyec[1])
        D_vec_proy=Transformaciones.norma3(vec_proyec)
        print("l2: ",l2)
        print("l1: ",l1)
        print("D_vec_proy: ",D_vec_proy)                
        Ang_int_a=GeometriaRobot.angulo_por_ley_del_coseno(l2,D_vec_proy,l1)
        theta2=atan_vector_proyec-Ang_int_a-Ang_Ofset
        print("Angulo Atan proyec",atan_vector_proyec, "Angulo offset: ", Ang_Ofset,"Angulo interior: ",Ang_int_a)
        print ("theta1: ",theta1," theta2: ", theta2)
        
        Ang_int_b=GeometriaRobot.angulo_por_ley_del_coseno(D_vec_proy,l2,l1)
        theta3=math.pi+(Ang_Ofset-Ang_1fset)-Ang_int_b
        print ("theta1: ",theta1," theta2: ", theta2," theta: ", theta3)
        angulos = [theta1, theta2, theta3]
        return angulos

        
        
        
        
        
        
        
        
        
        
        
                

