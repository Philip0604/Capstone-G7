# Version nueva de pid_message_node (copia con cambios, el original no se toco).
#
# Cambios respecto a pid_message_node.py:
#   1. Si la pista o la distancia al usuario no llegan hace mas de 'timeout_*' segundos,
#      NO se publica /pid_data. Asi el Arduino (TIMEOUT_RASPBERRY_MS = 500 ms) detiene
#      los motores. Antes se reenviaban los ultimos valores para siempre y el robot
#      seguia avanzando con errores viejos al perder la pista.
#   2. Freno por obstaculo: si /obstaculo/distancia esta entre 0 y 'distancia_parada'
#      tampoco se publica (el Arduino se detiene por timeout, sin rampa). Se reanuda
#      cuando el obstaculo se aleja mas de distancia_parada + 'margen_reanudar' o
#      desaparece (distancia = -1).
#   3. Fuera de MOVING (SETUP / PAUSED) se sigue mandando (0, 0, 0): el Arduino recibe
#      ordenes pero con distancia 0 la velocidad base es 0 -> quieto.
#
# Suscribe:
#   /lateral_error        (std_msgs/Float32)  de track_detection_node (solo con pista valida)
#   /angular_error        (std_msgs/Float32)  idem
#   /user_distance        (std_msgs/Int32)    ancho de la cara en px (face_detection_node)
#   /robot_state          (std_msgs/String)   SETUP / MOVING / PAUSED (audio_node)
#   /obstaculo/distancia  (std_msgs/Float32)  m al obstaculo mas cercano, -1 = ninguno
# Publica:
#   /pid_data             (geometry_msgs/Vector3)  x = error lateral, y = error angular,
#                                                  z = ancho de cara (px)
#
# Parametros (ros2 run control_pkg pid_message_node_nuevo --ros-args -p distancia_parada:=1.2):
#   frecuencia            15.0  Hz de publicacion
#   timeout_pista         0.5   s sin /lateral_error o /angular_error -> no se publica
#   timeout_distance      0.5   s sin /user_distance -> no se publica
#   usar_obstaculos       True  activa el freno por obstaculo
#   distancia_parada      1.5   m: obstaculo mas cerca que esto -> detenerse
#   margen_reanudar       0.3   m extra (histeresis) para volver a avanzar
#   timeout_obstaculo     1.0   s sin /obstaculo/distancia -> se considera "sin datos"
#   exigir_obstaculos     False True: sin datos de obstaculos el robot NO avanza (mas seguro);
#                               False: solo se avisa en el log

import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3
from std_msgs.msg import Int32, Float32, String


class PIDMessageNode(Node):
    def __init__(self):
        super().__init__("pid_message_node")

        # constantes:
        self.declare_parameter("frecuencia", 15.0)        # Hz
        self.declare_parameter("timeout_pista", 0.5)      # s
        self.declare_parameter("timeout_distance", 0.5)   # s
        self.declare_parameter("usar_obstaculos", True)
        self.declare_parameter("distancia_parada", 1.5)   # m
        self.declare_parameter("margen_reanudar", 0.3)    # m
        self.declare_parameter("timeout_obstaculo", 1.0)  # s
        self.declare_parameter("exigir_obstaculos", False)

        frecuencia = float(self.get_parameter("frecuencia").value)
        self.timeout_pista = float(self.get_parameter("timeout_pista").value)
        self.timeout_distance = float(self.get_parameter("timeout_distance").value)
        self.usar_obstaculos = bool(self.get_parameter("usar_obstaculos").value)
        self.distancia_parada = float(self.get_parameter("distancia_parada").value)
        self.margen_reanudar = float(self.get_parameter("margen_reanudar").value)
        self.timeout_obstaculo = float(self.get_parameter("timeout_obstaculo").value)
        self.exigir_obstaculos = bool(self.get_parameter("exigir_obstaculos").value)

        # variables: None significa que no se recibio el valor aun
        self.distance = None  # recibe un int
        self.lat_error = None
        self.ang_error = None
        self.t_lat = 0.0
        self.t_ang = 0.0
        self.t_distance = 0.0
        self.robot_state = "SETUP"

        self.dist_obstaculo = -1.0   # -1 = sin obstaculo
        self.t_obstaculo = 0.0
        self.frenado_obstaculo = False

        # recibe los diferentes valores que vienen de diferentes nodos
        self.sub_distance = self.create_subscription(Int32, "/user_distance", self.user_distance_callback, 10)
        self.sub_lat_error = self.create_subscription(Float32, "/lateral_error", self.lat_error_callback, 10)
        self.sub_ang_error = self.create_subscription(Float32, "/angular_error", self.ang_error_callback, 10)
        self.sub_robot_state = self.create_subscription(String, "/robot_state", self.robot_state_callback, 10)
        self.sub_obstaculo = self.create_subscription(Float32, "/obstaculo/distancia", self.obstaculo_callback, 10)

        # este nodo publica las variables del pid al topico /pid_data
        self.pid_pub = self.create_publisher(Vector3, "/pid_data", 10)

        # envia los valores a 'frecuencia' Hz (15 = fps de la camara)
        self.timer = self.create_timer(1.0 / frecuencia, self.public_values)

        self.get_logger().info(
            f"pid_message_node (nuevo): timeouts pista={self.timeout_pista}s distancia={self.timeout_distance}s, "
            f"freno por obstaculo={'si' if self.usar_obstaculos else 'no'} (< {self.distancia_parada} m)")

    def lat_error_callback(self, msg):
        self.lat_error = msg.data
        self.t_lat = time.monotonic()
        self.get_logger().info(f"Error lateral: {self.lat_error}", throttle_duration_sec=2.0)

    def ang_error_callback(self, msg):
        self.ang_error = msg.data
        self.t_ang = time.monotonic()
        self.get_logger().info(f"Error angular: {self.ang_error}", throttle_duration_sec=2.0)

    def user_distance_callback(self, msg):
        self.distance = msg.data
        self.t_distance = time.monotonic()
        self.get_logger().info(f"Distancia al usuario: {self.distance} (ancho px cara)", throttle_duration_sec=2.0)

    def robot_state_callback(self, msg):
        self.robot_state = msg.data

    def obstaculo_callback(self, msg):
        self.dist_obstaculo = float(msg.data)
        self.t_obstaculo = time.monotonic()

    def hay_que_frenar_por_obstaculo(self, ahora):
        """True si hay un obstaculo cerca (con histeresis) o, con exigir_obstaculos, si no hay datos."""
        if not self.usar_obstaculos:
            return False

        if ahora - self.t_obstaculo > self.timeout_obstaculo:
            if self.exigir_obstaculos:
                self.get_logger().warn("Sin datos de /obstaculo/distancia: no se envian ordenes al Arduino",
                                       throttle_duration_sec=2.0)
                return True
            self.get_logger().warn("Sin datos de /obstaculo/distancia: se avanza SIN freno por obstaculo",
                                   throttle_duration_sec=5.0)
            self.frenado_obstaculo = False
            return False

        d = self.dist_obstaculo
        if self.frenado_obstaculo:
            # se reanuda solo cuando el obstaculo desaparece o se aleja lo suficiente
            if d < 0 or d > self.distancia_parada + self.margen_reanudar:
                self.frenado_obstaculo = False
                self.get_logger().info("Obstaculo despejado: se reanuda")
        elif 0 <= d < self.distancia_parada:
            self.frenado_obstaculo = True
            self.get_logger().warn(f"Obstaculo a {d:.2f} m: robot detenido")
        return self.frenado_obstaculo

    def public_values(self):
        ahora = time.monotonic()

        # Fuera de MOVING: ordenes en 0 (el Arduino queda quieto con distancia 0)
        if self.robot_state != "MOVING":
            self.pid_pub.publish(Vector3(x=0.0, y=0.0, z=0.0))
            return

        # En MOVING solo se publica con datos frescos. Si no se publica, el Arduino
        # se detiene solo a los 500 ms (TIMEOUT_RASPBERRY_MS).
        if self.lat_error is None or self.ang_error is None:
            self.get_logger().warn("Pista aun no detectada: no se envian ordenes al Arduino", throttle_duration_sec=2.0)
            return
        if ahora - self.t_lat > self.timeout_pista or ahora - self.t_ang > self.timeout_pista:
            self.get_logger().warn("Pista perdida: no se envian ordenes al Arduino", throttle_duration_sec=2.0)
            return
        if self.distance is None or ahora - self.t_distance > self.timeout_distance:
            self.get_logger().warn("Distancia al usuario perdida: no se envian ordenes al Arduino", throttle_duration_sec=2.0)
            return
        if self.hay_que_frenar_por_obstaculo(ahora):
            return

        self.pid_pub.publish(Vector3(x=float(self.lat_error), y=float(self.ang_error), z=float(self.distance)))

    def destroy_node(self):
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PIDMessageNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
