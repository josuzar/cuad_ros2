import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
import math
import matplotlib.pyplot as plt
import matplotlib.animation as animation

# Clase que genera las posiciones de los joints
class JointPositionGenerator:
    def __init__(self):
        self.t = 0.0
        self.joint = 0.0

    def update_positions(self):
        self.t += 1 / 1000  # Simula 1 ms por ejecución
        self.joint = 0.2 * math.cos(2 * math.pi * self.t / 1)
        return self.t, self.joint  # Devuelve el tiempo y la posición del joint

# Clase que plotea en tiempo real
class JointPositionPlotter:
    def __init__(self, generator):
        self.generator = generator
        self.times = []      # Lista de tiempos
        self.positions = []  # Lista de posiciones

        # Configuración del gráfico
        self.fig, self.ax = plt.subplots()
        self.line, = self.ax.plot([], [], 'r-', label="Posición del Joint")
        self.ax.set_xlim(0, 2)   # Ventana inicial de 2 segundos
        self.ax.set_ylim(-0.3, 0.3)
        self.ax.set_xlabel("Tiempo (s)")
        self.ax.set_ylabel("Joint Position")
        self.ax.legend()
        self.ax.grid()

        # Iniciar animación (se actualiza cada 1 ms)
        self.ani = animation.FuncAnimation(self.fig, self.update_plot, interval=1, blit=True)

    def update_plot(self, frame):
        # Llamamos al método update_positions() para obtener t y la posición del joint
        t, pos = self.generator.update_positions()  
        self.times.append(t)
        self.positions.append(pos)

        # Actualizamos los datos del gráfico
        self.line.set_data(self.times, self.positions)

        # Ajustamos los límites del eje X para desplazarse con el tiempo
        if t > self.ax.get_xlim()[1]:
            self.ax.set_xlim(self.ax.get_xlim()[0] + 0.5, self.ax.get_xlim()[1] + 0.5)

        return self.line,

    def start(self):
        plt.show()  # Muestra la ventana del gráfico en vivo

# Función principal
def main():
    # Inicializa rclpy si fuera necesario (aquí se muestra para integrarlo en ROS2)
    rclpy.init()
    generator = JointPositionGenerator()       # Crea el generador de posiciones
    plotter = JointPositionPlotter(generator)    # Crea el ploteador
    plotter.start()                              # Inicia la visualización en tiempo real
    rclpy.shutdown()

if __name__ == '__main__':
    main()
