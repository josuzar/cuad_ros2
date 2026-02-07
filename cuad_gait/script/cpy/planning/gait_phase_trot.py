#!/usr/bin/env python3
from __future__ import annotations
from typing import Dict, Tuple


class GaitPhaseTrot:
    """
    Fase de trote por diagonales con fase integrada (robusta a dt pequeños).

    - La fase NO depende de t/T directamente.
    - Se integra internamente usando dt = t - t_prev.
    - Garantiza monotonía de fase, independientemente del reloj del simulador.

    Offsets (diagonales):
        back_iz + ade_de -> 0.0
        back_de + ade_iz -> 0.5

    Convención:
      Swing:  t_ciclo < tb*T
      Stance: t_ciclo >= tb*T

    Devuelve:
      phase[leg]   : fase (0..1)
      is_swing[leg]: True si swing
      u[leg]       : 0..1 dentro de swing o stance
    """

    def __init__(self, T: float = 0.6, tb: float = 0.4,
                 offsets: Dict[str, float] | None = None):

        self.T = float(T)
        self.tb = float(tb)

        if self.T <= 0.0:
            raise ValueError("T debe ser > 0")
        if not (0.0 < self.tb < 1.0):
            raise ValueError("tb debe estar en (0,1)")

        self.offsets = offsets or {
            "back_iz": 0.0,
            "ade_de":  0.0,
            "back_de": 0.5,
            "ade_iz":  0.5,
        }

        # ---- estado interno de fase ----
        self._phi = 0.0
        self._t_prev: float | None = None

    # -------------------------------------------------------------

    def reset(self) -> None:
        """Reinicia la fase interna (útil al habilitar/deshabilitar marcha)."""
        self._phi = 0.0
        self._t_prev = None

    # -------------------------------------------------------------

    def set_params(self, T: float | None = None, tb: float | None = None) -> None:
        if T is not None:
            self.T = float(T)
            if self.T <= 0.0:
                raise ValueError("T debe ser > 0")
        if tb is not None:
            self.tb = float(tb)
            if not (0.0 < self.tb < 1.0):
                raise ValueError("tb debe estar en (0,1)")

    # -------------------------------------------------------------

    def compute(self, t: float) -> Tuple[
        Dict[str, float], Dict[str, bool], Dict[str, float]
    ]:
        phase: Dict[str, float] = {}
        is_swing: Dict[str, bool] = {}
        u: Dict[str, float] = {}

        # Primera llamada: solo inicializa
        if self._t_prev is None:
            self._t_prev = float(t)
            return phase, is_swing, u

        # Integración de fase (monótona)
        dt = float(t) - self._t_prev
        self._t_prev = float(t)

        if dt < 0.0:
            dt = 0.0  # protección ante saltos de reloj

        self._phi = (self._phi + dt / self.T) % 1.0
        phi = self._phi

        # Cálculo por pierna
        for leg, off in self.offsets.items():
            ph = (phi + float(off)) % 1.0
            phase[leg] = ph

            t_ciclo = ph * self.T
            if t_ciclo < self.tb * self.T:
                is_swing[leg] = True
                u[leg] = t_ciclo / (self.tb * self.T)
            else:
                is_swing[leg] = False
                Ti = (1.0 - self.tb) * self.T
                u[leg] = (t_ciclo - self.tb * self.T) / Ti

        return phase, is_swing, u
