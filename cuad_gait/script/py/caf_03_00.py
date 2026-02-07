#!/usr/bin/env python3
import os
import xml.etree.ElementTree as ET
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rclpy.parameter import Parameter
from std_msgs.msg import Float32
from nav_msgs.msg import Odometry



#Clases generadas mías
from cuadrupedo.timesimulacion import SimTimeMonitor
from cuadrupedo.conf_robot import RobotConfig
from cuadrupedo.urdf_loader import URDFLoader
from cuadrupedo.procesa_angulos import ProcesadorDeAngulos
from cuadrupedo.JointCommandPublisher import JointCommandPublisher
from cuadrupedo.GeneradorTrayectoria import GeneradorTrayectoria
from cuadrupedo.InverseKinematicsLegged import InverseKinematicsLegged
from cuadrupedo.FootTargetsMarker import FootTargetsMarker
from cuadrupedo.SupportLineMarker import SupportLineMarker
from cuadrupedo.URDFInertials import URDFInertials
from cuadrupedo.CoMProjectorExact import CoMProjector  # el exacto
from cuadrupedo.CoMTrajectoryMarker import CoMTrajectoryMarker
from cuadrupedo.ZMPProjectorDynamic import ZMPProjectorDynamic


class DirectKinematicsNode(Node):
    def __init__(self):
        super().__init__('node_marcha')
          # Asegurar uso de tiempo simulado
        if not self.has_parameter('use_sim_time'):
             self.declare_parameter('use_sim_time', True)
        self.set_parameters([
            Parameter('use_sim_time', Parameter.Type.BOOL, True)
        ])
        

  # --- Parámetros de marcha (trayectoria) ---
        self.declare_parameter('T',   1.0)    # periodo de marcha
        self.declare_parameter('tb',  0.40)   # fracción de tiempo en balanceo
        self.declare_parameter('As',  0.04)   # altura de swing
        self.declare_parameter('Ab',  0.00)   # altura de apoyo (offset)
        self.declare_parameter('D',   0.00)   # longitud de paso (controlada por PID)
        self.declare_parameter('pr',  0.0)
        self.declare_parameter('rp',  0.0)
        self.declare_parameter('cd',  1.0)
        self.declare_parameter('ci',  1.0)
        self.declare_parameter('Dini',  -0.03)
        self.declare_parameter('Dinia',  0.00)

        # --- Parámetros del PID (tuneables por ros2 param set) ---
        self.declare_parameter('v_ref', 0.10)     # m/s objetivo
        self.declare_parameter('Kp',    2.0)
        self.declare_parameter('Ki',    0.4)
        self.declare_parameter('Kd',    0.05)
        self.declare_parameter('D_min', 0.00)
        self.declare_parameter('D_max', 0.2)
        self.declare_parameter('dt_pid', 0.1)    # periodo del PID (s) → 20 Hz

        self.pose_torso = None
        self.create_subscription(Odometry, '/odom', self._cb_odom, 10)


        self.config = RobotConfig("cuad_gait", "joints_maps.yaml", "links_maps_2.yaml")
        self.links_map = self.config.get_links_map()
        self.joints_map = self.config.get_legs_joints()
        self.Nombre_archivo_robot='descripcion_robot_modelo_contacto_geometria.urdf'
        self.urdf = URDFLoader(pkg= 'cuad_description',
                               urdf_file = self.Nombre_archivo_robot,
                               joints_map  = self.joints_map)
        #print(self.urdf._compute_offsets(self.joints_map))
        
        self.procesador = ProcesadorDeAngulos(
            node=self,
            joint_origins=self.urdf.joint_origins,
            legs_joints=self.joints_map
        )
 
        self.sim_tiempo=SimTimeMonitor(self)
        self.create_subscription(
            JointState,
            '/joint_states',
            self.procesador._callback,
            10
        )

        self.trayectoria = GeneradorTrayectoria(
            self.procesador,
            self.sim_tiempo,
            periodo=1.0,   # antes amplitud, ahora el parámetro clave
            tb=0.5,        # tiempo de balanceo
            D=0.040,        # distancia hacia adelante
            As=0.05,       # altura en swing
            Ab=0.0,
            axis_fwd=1,    # eje de avance
            axis_up=2      # eje vertical
        )
        self.marker_pub = FootTargetsMarker(self, frame_id="base_link", scale=0.02)       
       
        self.timerr=0.005
        self.create_timer(self.timerr, self.loop_marcha)  # cada 50 ms

        # En __init__ de DirectKinematicsNode (después de cargar urdf, maps y crear self.procesador):
        self.ik = InverseKinematicsLegged(self.joints_map,
                                        self.urdf.joint_origins,
                                        self.urdf.link_offsets)

        self.pub_cmd = JointCommandPublisher(self,
                                            self.joints_map,
                                            topic="/joint_group_effort_controller/joint_trajectory",
                                            dt_s=self.timerr,   # 0.005
                                            n_interp=3)
        self.support_line = SupportLineMarker(self, frame_id="base_link")



        self.urdf_inert = URDFInertials(pkg='cuad_description', urdf_file=self.Nombre_archivo_robot)


        # --- Proyector de Centro de Masa (CoM) ---
        self.comproj = CoMProjector(
            node=self,
            procesador=self.procesador,
            generador_tray=self.trayectoria,           # ✅ tu generador real
            urdf_inert=self.urdf_inert,                # ✅ tu modelo inercial
            joints_map=self.joints_map,                # ✅ tu mapa de articulaciones
            joint_origins=self.urdf.joint_origins,     # ✅ orígenes reales
            axis_up_body=2,
            axis_up_world=2,
            frame_base="base_link",
            frame_world="odom",
            topic_full="/visualization_marker_array_com_full",
        )
        self.CambiaPosInicial=0
        self.CambiaPosIniciala=0
        
        
        
        self.com_traj = CoMTrajectoryMarker(
        node=self,
        frame_id="odom",
        max_points=300000
        )
        

        self.zmp_proj = ZMPProjectorDynamic(
            node=self,
            com_function=self.comproj._com_exact,   # tu CoM exacto
            frame_world="odom",
            topic="/zmp_marker_array",
            max_trace_len=800
)
        
    #     # =======================
    #     #        PID VELOCIDAD
    #     # =======================
    #     # Medición de velocidad desde tu nodo velocidad_odom.py → /torso_speed (Float32, suavizada)
    #     self.v_meas = 0.0
    #     self.create_subscription(Float32, '/torso_speed', self._cb_speed, 10)

    #     # Estado PID
    #     self.err_i = 0.0
    #     self.err_prev = 0.0

    #     # Timer del PID
    #     self.dt_pid = float(self.get_parameter('dt_pid').value)
    #     self.create_timer(self.dt_pid, self._pid_step)

    # # ------- Callbacks -------
    # def _cb_speed(self, msg: Float32):
    #     self.v_meas = float(msg.data)

    # def _pid_step(self):
    #     # Lee parámetros (permite tuning online)
    #     v_ref = float(self.get_parameter('v_ref').value)
    #     Kp    = float(self.get_parameter('Kp').value)
    #     Ki    = float(self.get_parameter('Ki').value)
    #     Kd    = float(self.get_parameter('Kd').value)
    #     Dmin  = float(self.get_parameter('D_min').value)
    #     Dmax  = float(self.get_parameter('D_max').value)
    #     dt    = self.dt_pid

    #     # Error de velocidad
    #     err = v_ref - self.v_meas
    #     print(err)

    #     # PID con anti-windup simple (clamping)
    #     self.err_i += err * dt
    #     der = (err - self.err_prev) / dt
    #     u = Kp*err + Ki*self.err_i + Kd*der
    #     self.err_prev = err

    #     # Actualizar D con saturación y filtro
    #     D_actual = float(self.get_parameter('D').value)
    #     D_new = D_actual + u

    #     # Filtro exponencial para suavizar cambios
    #     alpha = 0.3
    #     D_new = alpha * D_new + (1-alpha) * D_actual

    #     # Limitar dentro de [D_min, D_max]
    #     D_new = max(Dmin, min(Dmax, D_new))

    #     # Asegurar que nunca se quede en cero absoluto
    #     if D_new < 0.01:
    #         D_new = 0.01       
        

    #     # Anti-windup: si satura y el control empuja fuera, deshacer integración
    #     if (D_new == Dmax and u > 0) or (D_new == Dmin and u < 0):
    #         self.err_i -= err * dt  # desintegrar el último paso

    #     # Reflejar en parámetro (inspección CLI) y aplicar a la marcha (efecto real)
    #     self.set_parameters([Parameter('D', Parameter.Type.DOUBLE, D_new)])
    #     self.trayectoria.D = D_new

    #     # Log breve para tuning
    #     self.get_logger().info(f"v={self.v_meas:.3f} m/s | D={D_new:.3f} | u={u:.3f}")


    def _cb_odom(self, msg: Odometry):
            self.pose_torso = msg.pose.pose
            self.odom_stamp = msg.header.stamp  # <-- nuevo


    def loop_marcha(self):
         self.sim_tiempo.tick()  # Actualiza el tiempo simulado
         objetivos = self.trayectoria.get_target_positions() # Debe de generar las posiciones de las trayectorias
         self.marker_pub.publish_targets(objetivos)         # Genera objetivos y publícalos
         self.procesador.actualizar_estado_actual()

        #  print("Posicion inicial", self.procesador.initial_positions)     
         # IK solo cuando haya data inicial y objetivos
         if objetivos and self.procesador.positions:
            ang = self.ik.solve(objetivos)
            if ang:
                self.pub_cmd.publish(ang)    
         # Línea de pies en apoyo
         t = self.sim_tiempo._t_last_s
         stance = self.trayectoria.legs_in_support(t) if t is not None else [] 
         if len(stance) == 2:
            l1, l2 = stance
            if l1 in self.procesador.positions and l2 in self.procesador.positions:
                p1 = self.procesador.positions[l1][3]
                p2 = self.procesador.positions[l2][3]
                self.support_line.publish(p1, p2, width=0.002)
                        
         self.trayectoria.periodo=self.get_parameter("T").value    
         self.trayectoria.Ab=self.get_parameter("Ab").value
         self.trayectoria.As=self.get_parameter("As").value
         self.trayectoria.tb=self.get_parameter("tb").value
         self.trayectoria.D=self.get_parameter("D").value
         self.Dini=self.get_parameter("Dini").value
         self.Dinia=self.get_parameter("Dinia").value
         
        
         
         
         if self.CambiaPosInicial!=self.Dini:
             
            if self.procesador.positions: 
               for leg, pos_inicial in self.procesador.initial_positions.items():
                
                 pos_inicial[3][1]+=self.Dini
                 print(" se imprime Dini",self.Dini)
               
                    #objetivos[leg]=p0  #Testear, borrar después del testeo
            self.CambiaPosInicial= self.Dini
              
         if self.CambiaPosIniciala!=self.Dinia:
             
            if self.procesador.positions: 
               for leg, pos_inicial in self.procesador.initial_positions.items():
                
                 pos_inicial[3][2]+=self.Dinia                 
                 print(" se imprime Dini",self.Dinia)
               
                    #objetivos[leg]=p0  #Testear, borrar después del testeo
            self.CambiaPosIniciala= self.Dinia             

           # Proyección del CoM respecto al mundo (odom)
         if self.pose_torso is not None and hasattr(self, "odom_stamp"):
            ret = self.comproj.publish(self.sim_tiempo._t_last_s, self.pose_torso)
            self.zmp_proj.publish(self.pose_torso, stamp_msg=self.odom_stamp)  # <-- cambia firma
            if ret is not None:
                _, p_world_z0, _, _ = ret
                self.com_traj.update(p_world_z0)



         print("Valor de D", self.trayectoria.D)
        # print(self.trayectoria.Ab)





def main(args=None):
    rclpy.init(args=args)
    node = DirectKinematicsNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()

