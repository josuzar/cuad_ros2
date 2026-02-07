#!/usr/bin/env python3
"""
Nodo ROS 2 de test (planeamiento) para:
- planning/gait_phase_trot.py  -> GaitPhaseTrot
- trajectory/trajectory_trot.py -> TrajectoryTrot

Usa tu SimTimeMonitor (tiempo simulado).
Valida:
1) En trote: siempre 2 patas en swing y son diagonales.
2) Continuidad espacial (sin saltos grandes).
3) En swing: el pie no debe bajar por debajo de z nominal.
4) Periodicidad simple (opcional: chequeo al final de 1 ciclo).
"""

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
import numpy as np

from planning.sim_time_monitor import SimTimeMonitor
from planning.gait_phase_trot import GaitPhaseTrot
from planning.trajectory_trot import TrajectoryTrot


class TestTrotNode(Node):

    def __init__(self):
        super().__init__("test_trot_node")

        # --- Sim time ---
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])

        # --- Parámetros de test (ajusta si deseas) ---
        self.T  = 1.0
        self.tb = 0.4
        self.D  = 0.06
        self.As = 0.03
        self.Ab = 0.0

        # --- Clases bajo prueba ---
        self.gait = GaitPhaseTrot(T=self.T, tb=self.tb)
        self.traj = TrajectoryTrot(
            gait_phase=self.gait,
            D=self.D,
            As=self.As,
            Ab=self.Ab,
            axis_fwd=1,
            axis_up=2
        )

        # --- Posición nominal de pies (marco torso/base_link) ---
        # Nota: valores referenciales. Solo se usan como "p0" para ver continuidad.
        self.p0_map = {
            "back_iz": np.array([0.00, -0.10, -0.25]),
            "back_de": np.array([0.00,  0.10, -0.25]),
            "ade_iz":  np.array([0.20, -0.10, -0.25]),
            "ade_de":  np.array([0.20,  0.10, -0.25]),
        }

        self.sim_time = SimTimeMonitor(self)

        self.last_targets = None
        self.last_log_k = -1

        # Umbrales (mecatrónica: tolerancia para detectar saltos)
        self.dp_max = 0.04   # salto máximo permitido por tick (m)
        self.eps_z  = 1e-4   # tolerancia vertical

        self.dt = 0.02  # 50 Hz (test)
        self.create_timer(self.dt, self.step)

        self.get_logger().info("🧪 TestTrotNode listo (usando SimTimeMonitor).")

    def step(self):
        # Actualiza tiempo simulado
        t = self.sim_time.tick()
        if t is None:
            return  # esperando primer tick válido

        # Ejecuta fase y trayectoria
        phase, is_swing, u = self.gait.compute(t)
        targets = self.traj.get_targets(self.p0_map, t)

        if not targets:
            self.get_logger().warn("Targets vacíos (p0_map vacío o error).")
            return

        # =========================
        # TEST 1: trote diagonal
        # =========================
        swing_legs = {leg for leg, sw in is_swing.items() if sw}
        ok_diagonal = (swing_legs == {"back_iz", "ade_de"}) or (swing_legs == {"back_de", "ade_iz"})
        if len(swing_legs) != 2 or not ok_diagonal:
            self.get_logger().error(
                f"[GAIT] Swing inválido: swing={sorted(list(swing_legs))} (esperado diagonales)"
            )

        # u debe estar en [0,1]
        for leg, uu in u.items():
            if uu < -1e-6 or uu > 1.0 + 1e-6:
                self.get_logger().error(f"[GAIT] u fuera de rango en {leg}: u={uu:.3f}")

        # =========================
        # TEST 2: continuidad espacial
        # =========================
        if self.last_targets is not None:
            for leg in targets.keys():
                dp = float(np.linalg.norm(targets[leg] - self.last_targets[leg]))
                if dp > self.dp_max:
                    self.get_logger().warn(f"[TRAJ] Salto alto en {leg}: Δp={dp:.3f} m @ t={t:.3f}s")

        # =========================
        # TEST 3: condición vertical en swing
        # =========================
        for leg, p in targets.items():
            z0 = float(self.p0_map[leg][2])
            z  = float(p[2])
            if is_swing.get(leg, False):
                # en swing debe subir (no caer por debajo de nominal)
                if z < z0 - self.eps_z:
                    self.get_logger().error(f"[TRAJ] {leg} baja en swing: z={z:.4f} < z0={z0:.4f}")

        # =========================
        # LOG (2 Hz aprox)
        # =========================
        k = int(t * 2.0)
        if k != self.last_log_k:
            self.last_log_k = k
            self.get_logger().info(
                f"t={t:.2f}s | swing={sorted(list(swing_legs))} | "
                f"u(back_iz)={u.get('back_iz',0.0):.2f}"
            )

        self.last_targets = targets


def main(args=None):
    rclpy.init(args=args)
    node = TestTrotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
