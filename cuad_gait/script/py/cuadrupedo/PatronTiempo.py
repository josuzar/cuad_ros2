#!/usr/bin/env python3


import numpy as np

class PatronTiempo:
    """
    Trayectoria del pie en función de t (sim) exclusivamente.
    - Balanceo (fb): avance mínimo-jerk y elevación senoidal.
    - Impulso (fi): retroceso a velocidad constante y hundimiento Ab.
    Ejes por defecto: avance=Z (2), vertical=Y (1). Ajusta si lo requieres.

    """
    def __init__(self,
                T=1.0,        # Periodo total del ciclo
                tb=0.4,       # fracción Tiempo de balanceo (swing time)
                D=0.10,       # Desplazamiento hacia adelante
                As=0.03,      # Altura en swing
                Ab=0.0,       # Altura  de bajada
                axis_fwd=1,   # Índice eje de avance
                axis_up=2):   # Índice eje vertical
            
            # Asignación de parámetros
            # Tiempos
            self.T = T      # este es el periodo completo de la trayectoria Tb+Ti
            self.tb = tb   # porcentaje Tiempo de balanceo ]0;1[
                            # se tiene Ti: tiempo de impulso (Ti=1-Tb) 

            # Desplazamientos y alturas
            self.D = D
            self.As = As
            self.Ab = Ab

            # Ejes
            self.axF = axis_fwd
            self.axU = axis_up        

    @staticmethod
    def _min_jerk(s: float) -> float: # De cero a uno suaviza la llegada y la partida
        # polinomio C^2: 10s^3 - 15s^4 + 6s^5 (Siciliano & Khatib, 2016)
        return   10*s**3 - 15*s**4 + 6*s**5


    def fb(self, p0: np.ndarray, t_loc: float) -> np.ndarray:
        """Balanceo con t_loc ∈ [0, tb*T)."""
        s  = t_loc/(self.tb*self.T)          # 0 a 1
        sj = self._min_jerk(s)
        p  = p0.copy()
        p[self.axF] += -self.D/2 + self.D*s
        #p[self.axF] += -self.D/2 +  self.D * (s - (1.0 / (2.0 * np.pi)) * np.sin(2.0 * np.pi * s))                 # -D/2 → +D/2
        a= self.As*((np.sin(np.pi*sj))**2)
        p[self.axU] += a            # elevación suave
        #print(a)
        return p

    def fi(self, p0: np.ndarray, t_loc: float) -> np.ndarray:
        """Impulso con t_loc ∈ [tb*T, T)."""
        Ti = (1.0 - self.tb)*self.T 
        s  = (t_loc - self.tb*self.T)/Ti    # 0..1
        sj  = self._min_jerk(s)
        p  = p0.copy()
        p[self.axF] += +self.D/2 - self.D*s   # +D/2 → -D/2
        #p[self.axF] += +self.D/2 - self.D * (s - (1.0 / (2.0 * np.pi)) * np.sin(2.0 * np.pi * sj)) 
        p[self.axU] -= self.Ab *((np.sin(np.pi*sj) )**2)                                # hundimiento
        return p

    def pose(self, p0: np.ndarray, t: float, phase: float=0.0) -> np.ndarray:
        """Selector sin estado: usa (t+phase) mod T y decide fb o fi."""
        t_ciclo = (t + phase) % self.T  #Se actualiza según tiempo.
        #print(t_ciclo)
        #print("Fase: ",phase)

        # Selección de movimiento según fase
        if t_ciclo < self.tb * self.T:
            #print("En balanceo: ",t_ciclo,"\n")
            return self.fb(p0, t_ciclo)  # fase de balanceo

        else:
            #print("En impulso: ",t_ciclo,"\n")
            return self.fi(p0, t_ciclo)  # fase de impulso

