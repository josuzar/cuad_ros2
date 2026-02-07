#!/usr/bin/env python3
from rclpy.node import Node

class SimTimeMonitor:
    """
    Encapsula el conteo de tiempo simulado usando rclpy.Clock.
    - Inicializa t0 y último tiempo en la primera invocación.
    - Calcula dt_sim (s) desde t0 (no el paso instantáneo).
    - Solo dispara el callback si el tiempo simulado avanzó.
    """
    def __init__(self, node: Node):
        self._node = node
        self._clock = node.get_clock()
        self._log = node.get_logger()

        self._t0_s = None
        self._t_last_s = None

    def reset(self):
        """Permite rearmar el conteo (p.ej., al reiniciar la sim)."""
        self._t0_s = None
        self._t_last_s = None

    def tick(self):
        """
        Llamar desde un timer: actualiza tiempos y llama step_callback(dt_total_s).
        Retorna el último tiempo simulado (ns) o None si aún no inicializa.
        """
        now_sim = self._clock.now()
        t_sim_s = now_sim.nanoseconds * 1e-9

        # Primera pasada: fijar referencias
        if self._t0_s is None:
            #print("dentro de _t0_s")
            self._t0_s = t_sim_s
            self._t_last_s = 0.0  # empieza en cero

            return None

        dt_total_s = t_sim_s - self._t0_s
 

        #self._log.info(f"⏳ Desde t0 → Sim: {dt_total_s:.9f}s")

        # Solo si avanzó el tiempo simulado (evita repetir en pausas o retrocesos)
        if self._t_last_s is None or t_sim_s > self._t_last_s:
            self._t_last_s = round(dt_total_s, 6)
            #print("Print último tiempo tick self._t_last_s",self._t_last_s)
        # print("Tiempo total ",dt_total_s)
        return self._t_last_s