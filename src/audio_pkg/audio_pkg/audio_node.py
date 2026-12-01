import serial
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String


class MainNode(Node):
    def __init__(self):
        super().__init__('audio_node')

        # UART en Raspberry Pi (GPIO 14 = TX, GPIO 15 = RX -> /dev/serial0)
        self.SERIAL_PORT = '/dev/serial0'
        self.BAUD_RATE = 115200

        # constantes
        self.max_travel_dist = 500 # distancia maxima para recorrer dada por setup (en metros)
        self.distance_setting = 20 # distancia que se suma o resta al hacer setup de distancia a correr (con B y C)

        # variables de topicos
        self.recent_distance = 0.0
        self.speed_aprox = 0.0
        self.user_found = False
        self.total_distance = 0.0
        self.setup_dist = 0 # distancia a recorrer en metros

        # Estado de la máquina de estados (controlada por pulsaciones del control)
        self.state = "SETUP"  # estados: SETUP, PAUSED, MOVING

        try:
            self.ser = serial.Serial(self.SERIAL_PORT, self.BAUD_RATE, timeout=0)
            self.ser.reset_input_buffer()
            self.get_logger().info(f"UART conectado en {self.SERIAL_PORT} a {self.BAUD_RATE} baud")
        except serial.SerialException as e:
            self.ser = None
            self.get_logger().error(f"No se pudo abrir {self.SERIAL_PORT}: {e}")

        # Subscripciones
        self.sub_distance = self.create_subscription(Float32, "/distance_traveled", self.distance_callback, 10)
        self.sub_speed = self.create_subscription(Float32, "/speed_aprox", self.speed_callback, 10)
        self.sub_user_detect = self.create_subscription(Bool, "/user_detected", self.user_detect_callback, 10)

        # Publicador del estado actual hacia otros nodos (motores, visión, etc.)
        self.pub_state = self.create_publisher(String, "/robot_state", 10)

        # Timers
        self.serial_timer = self.create_timer(0.05, self.read_esp32)  # 20 Hz para leer control
        self.dist_timer = self.create_timer(0.5, self.dist_traveled)     # cada medio segundo se aumenta distancia recorrida
        self.timer = self.create_timer(0.1, self.arduino_info)        # 10 Hz para audio/telemetría
        self.get_logger().info("Inicio de log nodo principal")

    def distance_callback(self, msg):
        self.recent_distance = msg.data

    def speed_callback(self, msg):
        self.speed_aprox = msg.data

    def user_detect_callback(self, msg):
        self.user_found = msg.data

    def read_esp32(self):
        """Lee caracteres individuales ('A', 'B', 'C', 'D') sin bloquear el nodo."""
        if self.ser is None or self.ser.in_waiting == 0:
            return

        try:
            raw_bytes = self.ser.read(self.ser.in_waiting)
            chars = raw_bytes.decode('utf-8', errors='ignore')
            for c in chars:
                if c in ('A', 'B', 'C', 'D'):
                    self.on_button_pressed(c)
        except serial.SerialException as e:
            self.get_logger().error(f"Error leyendo UART: {e}")

    def on_button_pressed(self, btn: str):
        """Se ejecuta una vez cada vez que se presiona un botón en el control."""
        prev_state = self.state

        if btn == 'A':
            if self.state == "SETUP" and self.setup_dist > 0:
                self.state = "MOVING"

            elif self.state == "MOVING": # apretar A mientras se mueve detiene el robot (en pausa)
                self.state = "PAUSED"
            elif self.state == "PAUSED":
                self.state = "MOVING"
        elif btn == 'B':
            if self.state == "SETUP" and self.setup_dist <= self.max_travel_dist:
                self.setup_dist += self.distance_setting
            if self.state == "MOVING":
                self.send_to_esp32("AUDIO_STATUS\n")  # cambiar por audio que diga distancia recorrida
        elif btn == 'C':
            if self.state == "SETUP" and self.setup_dist > 0:
                self.setup_dist -= self.distance_setting
        elif btn == 'D':
            if self.state == "PAUSED":
                self.state = "SETUP"   # retorna a modo setup
            # tal vez agregar para cambiar modo de funcionamiento (desde setup)

        self.get_logger().info(f"Botón {btn} presionado | Estado: {prev_state} -> {self.state}")

        if self.state != prev_state:
            msg = String()
            msg.data = self.state
            self.pub_state.publish(msg)

    def send_to_esp32(self, text: str):
        """Envía comandos al ESP32 (ej. para activar audios en el parlante)."""
        if self.ser is not None and self.ser.is_open:
            self.ser.write(text.encode('utf-8'))

    def dist_traveled(self):
        if self.state == "SETUP":
            self.total_distance = 0
        if self.state == "MOVING":
            self.total_distance += self.recent_distance
            if self.total_distance >= self.setup_dist:
                self.state = "SETUP"
                self.total_distance = 0
                self.send_to_esp32("AUDIO_STATUS\n")  # agregar que avise entrenamiento terminado

    def arduino_info(self):
        # self.get_logger().info(
        #     f"Distancia recorrida: {self.total_distance:.2f} m | "
        #     f"Velocidad aproximada: {self.speed_aprox:.2f} m/s | "
        #     f"Usuario encontrado: {'Sí' if self.user_found else 'No'}")
        pass

    def destroy_node(self):
        if hasattr(self, 'ser') and self.ser is not None and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MainNode()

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