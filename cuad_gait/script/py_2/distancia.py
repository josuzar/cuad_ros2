#!/usr/bin/env python3
import numpy as np
def distancia_entre_puntos(p1, p2):
    return np.linalg.norm(np.array(p1) - np.array(p2))

p1 = (0.2, 0.15, 0.0)  # cadera_frontal_izq
p2 = (0.35, 0.15, -0.1)  # rodilla_frontal_izq

distancia = distancia_entre_puntos(p1, p2)
print(f"Longitud del muslo: {distancia:.3f} m")
