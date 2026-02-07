
#!/usr/bin/env python3
from cuadrupedo.procesa_angulos import ProcesadorDeAngulos
from cuadrupedo.timesimulacion import SimTimeMonitor
from cuadrupedo.PatronTiempo import PatronTiempo
import numpy as np


class GeneradorTrayectoria:
    
    def __init__(
        self,
        procesador: ProcesadorDeAngulos,   # posiciones iniciales de pies (URDF)
        sim_time: SimTimeMonitor,          # tiempo simulado ROS2/Gazebo
        periodo: float = 1.0,              # ciclo total T [s]
        tb: float = 0.4,                   # fracción de balanceo dentro del ciclo
        D: float = 0.10,                   # longitud de paso (avance total)
        As: float = 0.03,                  # altura de despeje en balanceo
        Ab: float = 0.0,                   # hundimiento en apoyo
        axis_fwd: int = 1,                 # eje de avance (ej. Y=1)
        axis_up: int = 2                   # eje vertical (ej. Z=2)
    ):
        self.periodo=periodo
        self.tb=tb
        self.D=D
        self.As=As
        self.Ab=Ab
        self.axis_fwd=axis_fwd
        self.axis_up=axis_up
        self.procesador = procesador
        self.sim_time = sim_time

        self.patron     = PatronTiempo(T=self.periodo, tb=self.tb, D=self.D, As=self.As, Ab=self.Ab,
                                       axis_fwd=self.axis_fwd, axis_up=self.axis_up)
        self.phase = {'ade_iz':0.0, 
                      'back_de':0.0,
                      'ade_de':self.periodo*0.5, 
                      'back_iz':self.periodo*0.5}   # inicia desde la parte central arriba y el otro desde abajo punto de inicio
        
    # En GeneradorTrayectoria.py
    def legs_in_support(self, t: float) -> list[str]:
        # Impulso = apoyo cuando t_ciclo ≥ tb*T
        return [leg for leg, ph in self.phase.items()
                if ((t + ph) % self.periodo) >= (self.tb * self.periodo)]



    def get_target_positions(self) -> dict[str, np.ndarray]:
        """
        Retorna las posiciones objetivo para cada pie, aplicando movimiento sinusoidal
        adelante–atrás respecto a la posición inicial.
        """
        self.patron.T=self.periodo
        self.patron.tb=self.tb
        self.patron.D=self.D
        self.patron.As=self.As
        self.patron.Ab=self.Ab
        self.phase['ade_de']=self.periodo*0.5
        self.phase['back_iz']=self.periodo*0.5 
        
        if self.procesador.initial_positions is None or self.sim_time._t_last_s is None:
            return {}
        t = self.sim_time._t_last_s  # tiempo simulado actual
        objetivos = {}


        for leg, pos_inicial in self.procesador.initial_positions.items():
                    p0 = pos_inicial[3].copy()
                    objetivos[leg] = self.patron.pose(p0, t, self.phase.get(leg, 0.0))
                    #objetivos[leg]=p0  #Testear, borrar después del testeo
                    
        return objetivos

