#!/usr/bin/env python3
from __future__ import annotations
import numpy as np
from typing import Dict

from planning.gait_phase_trot import GaitPhaseTrot


class TrajectoryTrot:
    """
    Genera p_des[leg] en marco torso.

    - Usa GaitPhaseTrot para obtener: is_swing[leg], u[leg], phase[leg]
    - Swing: interpolacion minimo-jerk + elevacion suave
    - Stance: retroceso (simula avance) con perfil suave

    Parametros:
      D  : longitud de paso (m). Si D=0 -> trote en sitio.
      As : altura swing (m)
      axis_fwd: eje avance (0=X,1=Y,2=Z)
      axis_up : eje vertical (0=X,1=Y,2=Z)
    """

    def __init__(
        self,
        gait_phase: GaitPhaseTrot,
        D: float = 0.06,
        As: float = 0.03,
        Ab: float = 0.0,
        axis_fwd: int = 1,
        axis_up: int = 2,
    ):
        self.gait = gait_phase
        self.D = float(D)
        self.As = float(As)
        self.Ab = float(Ab)
        self.axF = int(axis_fwd)
        self.axU = int(axis_up)
        self.last_As=None
        self.last_D=None
        print()

    @staticmethod
    def _min_jerk(s: float) -> float:
        # 10s^3 - 15s^4 + 6s^5 (perfil C^2)
        return 10*s**3 - 15*s**4 + 6*s**5
    

    def get_targets(self, p0_map: Dict[str, np.ndarray], t: float) -> Dict[str, np.ndarray]:
        """
        p0_map[leg] : posicion nominal del pie (3,) en marco torso
        t           : tiempo simulado (seg) -> usa tu SimTimeMonitor.tick()

        Retorna:
          targets[leg] : np.ndarray(3,)
        """
        if not p0_map:
            return {}

        phase, is_swing, u = self.gait.compute(t)
        targets: Dict[str, np.ndarray] = {}

        for leg, p0 in p0_map.items():
            uu = float(u.get(leg, 0.0))
            s=uu
            sj = self._min_jerk(uu)
            p = p0.copy()

            if is_swing.get(leg, True):
                # Swing: -D/2 -> +D/2 (adelanta el pie) + elevacion
                p[self.axF] += (-0.5*self.D) + (self.D * sj)
                p[self.axU] += self.As * (np.sin(np.pi * sj) ** 2)
            else:
                # Stance: +D/2 -> -D/2 (retroceso relativo) + hundimiento opcional
                p[self.axF] += (+0.5*self.D) - (self.D * s)
                p[self.axU] -= self.Ab * (np.sin(np.pi * sj) ** 2)

            targets[leg] = p

        return targets
