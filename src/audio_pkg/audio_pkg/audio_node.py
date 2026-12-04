import serial
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String


class MainNode(Node):
    # constantes
    MAX_TRAVEL_DIST = 500 # distancia maxima para recorrer dada por setup (en metros)
    MAX_TRAVEL_TIME = 30 # tiempo maximo para recorrer son 30 minutos
    DIST_CHANGE = 20 # distancia que se suma o resta al hacer setup de distancia a correr (con B y C)
    TIME_CHANGE = 5 # se auemnta o disminuye por 5 minutos el tiempo de entrenamiento
    AUDIO_MSGS = {  # son los comandos de voz que se pueden reproducir
        "DERECHA":              b'1\n',  # comienza giro a la derecha
        "IZQUIERDA":            b'2\n', # comienza giro a izquierda
        "PAUSA":                b'3\n', # se detiene y se pone en pausa el robot
        "INICIO":               b'4\n', # inicia el recorrido
        "DIST_RECORRIDA_1":     b"5\n", # menos del 25% de la distancia setup recorrida
        "DIST_RECORRIDA_2":     b"6\n", # menos del 50% de la distancia setup recorrida
        "DIST_RECORRIDA_3":     b"7\n", # menos del 75% de la distancia setup recorrida
        "DIST_RECORRIDA_4":     b"8\n", # menos del 100% de la distancia setup recorrida
        "REANUDAR":             b"9\n",  # se reanuda el entrenamiento (despues de pausa)
        "USUARIO_NO_DETECTADO": b"10\n", # el usuario sale sale del frame de la camara
        "TERMINO":              b"11\n", # se completa el entrenamiento
        "MAS_TIEMPO":           b"12\n", # se aumenta tiempo de entrenamiento
        "MENOS_TIEMPO":         b"13\n", # se disminuye tiempo de entrenamiento
        "MAS_DIST":             b"14\n", # se aumenta distancia de entrenamiento
        "MENOS_DIST":           b"15\n", # se disminuye distancia de entrenamiento
        "MODO_TIEMPO":          b"16\n", # se cambia a modo tiempo
        "MODO_DISTANCIA":       b"17\n", # se cambia a modo distancia
        "OBSTACULO_DETECTADO":  b"18\n",
        "REINICIAR":            b"19\n", # se reinicia el entrenamiento actual
        "OBSTACULO_NO_ENCONTRADO": b"20\n", # el obstaculo se movio
        "TIEMPO_PASADO_1":      b"21\n",
        "TIEMPO_PASADO_2":      b"22\n",
        "TIEMPO_PASADO_3":      b"23\n",
        "TIEMPO_PASADO_4":      b"24\n",
    }
    # UART en Raspberry Pi (GPIO 14 = TX, GPIO 15 = RX -> /dev/serial0)
    SERIAL_PORT = '/dev/serial0'
    BAUD_RATE = 115200

    
    def __init__(self):
        super().__init__('audio_node')
        # variables de topicos
        self.speed_aprox = 0.0
        self.user_found = False
        self.total_distance = 0.0
        self.setup_dist = 0 # distancia a recorrer en metros
        self.setup_time = 0 # tiempo de entrenamiento en segundos
        self.time_mode = False # si se corre por cierta cantidad de tiempo (true) o distancia (false)
        self.time_passed = 0
        self.obst_detected = False
        self.last_tick = time.monotonic()
        self.obst_pause = False # indica si esta en pausa debido a un obstaculo o no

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
        self.sub_obst_detect = self.create_subscription(Bool, '/obstaculo/detectado', self.obst_detect_callback, 10)

        # Publicador del estado actual hacia otros nodos (motores, visión, etc.)
        self.pub_state = self.create_publisher(String, "/robot_state", 10)

        # Timers
        self.serial_timer = self.create_timer(0.05, self.read_esp32)  # 20 Hz para leer control
        self.timer = self.create_timer(0.1, self.time_and_info)        # 10 Hz para audio/telemetría
        self.get_logger().info("Inicio de log nodo principal")

    def distance_callback(self, msg):
        recent_distance = msg.data
        if self.state == "MOVING" and not self.time_mode:
            self.total_distance += recent_distance
            if self.total_distance >= self.setup_dist:
                self.state = "SETUP"
                self.total_distance = 0
                self.setup_dist = 0
                self.play_audio("TERMINO")  # se avisa que termino el etrenamiento y se devuelve a setup
                msg = String()
                msg.data = self.state
                self.pub_state.publish(msg)

    def speed_callback(self, msg):
        self.speed_aprox = msg.data

    def user_detect_callback(self, msg):
        prev_user_found = self.user_found
        self.user_found = msg.data
        if not self.user_found and prev_user_found and self.state == "MOVING":
            self.play_audio("USUARIO_NO_DETECTADO")

    def obst_detect_callback(self, msg):
        prev_obst_detect = self.obst_detected
        self.obst_detected = msg.data
        if self.obst_detected and not prev_obst_detect and self.state == "MOVING":
            self.play_audio("OBSTACULO_DETECTADO")
            # self.state = "PAUSED"
            # self.obst_pause = True
            # msg = String()
            # msg.data = self.state
            # self.pub_state.publish(msg)
        elif not self.obst_detected and prev_obst_detect and self.state == "PAUSED" and self.obst_pause:
            self.play_audio("OBSTACULO_NO_ENCONTRADO")
            # self.state = "MOVING"
            # self.obst_pause = False
            # msg = String()
            # msg.data = self.state
            # self.pub_state.publish(msg)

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
            if self.state == "SETUP" and ((self.setup_dist > 0 and not self.time_mode) or (self.setup_time > 0 and self.time_mode)): # inicia entrenamiento
                self.state = "MOVING"
                self.total_distance = 0
                self.time_passed = 0
                self.last_tick = time.monotonic()
                self.play_audio("INICIO")
            elif self.state == "MOVING": # apretar A mientras se mueve detiene el robot (en pausa)
                self.state = "PAUSED"
                self.play_audio("PAUSA")
            elif self.state == "PAUSED" and not self.obst_pause:
                self.state = "MOVING"
                self.last_tick = time.monotonic()
                self.play_audio("REANUDAR")

        elif btn == 'B':
            if self.state == "SETUP":
                if not self.time_mode and self.setup_dist < self.MAX_TRAVEL_DIST:
                    self.setup_dist += self.DIST_CHANGE
                    self.play_audio("MAS_DIST")
                if self.time_mode and self.setup_time < self.MAX_TRAVEL_TIME:
                    self.setup_time += self.TIME_CHANGE
                    self.play_audio("MAS_TIEMPO")
            if self.state == "MOVING" and not self.time_mode:  # se indica distancia recorrida del total
                percent_traveled = self.total_distance / self.setup_dist
                if percent_traveled < 0.25:
                    self.play_audio("DIST_RECORRIDA_1")
                elif percent_traveled < 0.50:
                    self.play_audio("DIST_RECORRIDA_2")
                elif percent_traveled < 0.75:
                    self.play_audio("DIST_RECORRIDA_3")
                elif percent_traveled < 1.00:
                    self.play_audio("DIST_RECORRIDA_4")
            elif self.state == "MOVING" and self.time_mode:  # se indica distancia recorrida del total
                percent_time = self.time_passed / (self.setup_time*60)
                if percent_time < 0.25:
                    self.play_audio("TIEMPO_PASADO_1")
                elif percent_time < 0.50:
                    self.play_audio("TIEMPO_PASADO_2")
                elif percent_time < 0.75:
                    self.play_audio("TIEMPO_PASADO_3")
                elif percent_traveled < 1.00:
                    self.play_audio("TIEMPO_PASADO_4")

        elif btn == 'C':
            if self.state == "SETUP":
                if not self.time_mode and self.setup_dist > 0:
                    self.setup_dist -= self.DIST_CHANGE
                    self.play_audio("MENOS_DIST")
                if self.time_mode and self.setup_time > 0:
                    self.setup_time -= self.TIME_CHANGE
                    self.play_audio("MENOS_TIEMPO")

        elif btn == 'D':
            if self.state == "SETUP":
                self.time_mode = not self.time_mode # cambiar de modo a time o distancia
                self.setup_dist = 0
                self.setup_time = 0
                if self.time_mode:
                    self.play_audio("MODO_TIEMPO")
                if not self.time_mode:
                    self.play_audio("MODO_DISTANCIA")
            elif self.state == "PAUSED":
                self.state = "SETUP"   # retorna a modo setup (se reinicia)
                self.total_distance = 0
                self.time_passed = 0
                self.setup_dist = 0
                self.setup_time = 0
                self.obst_pause = False
                self.play_audio("REINICIAR")

        self.get_logger().info(f"Botón {btn} presionado | Estado: {prev_state} -> {self.state}")

        if self.state != prev_state:
            msg = String()
            msg.data = self.state
            self.pub_state.publish(msg)

    def play_audio(self, audio_cmd: str):
        """Envía el número del mensaje a reproducir en el parlante"""
        if self.ser is not None and self.ser.is_open and audio_cmd in self.AUDIO_MSGS:
            self.ser.write(self.AUDIO_MSGS[audio_cmd])

    def time_and_info(self):
        # self.get_logger().info(
        #     f"Distancia recorrida: {self.total_distance:.2f} m | "
        #     f"Velocidad aproximada: {self.speed_aprox:.2f} m/s | "
        #     f"Usuario encontrado: {'Sí' if self.user_found else 'No'}")
        
        now = time.monotonic()
        dt = now - self.last_tick
        self.last_tick = now

        if self.state == "MOVING":
            self.time_passed += dt
            if self.time_mode and self.time_passed >= self.setup_time*60:
                self.state = "SETUP"
                self.time_passed = 0
                self.setup_time = 0
                self.play_audio("TERMINO")  # se avisa que termino el etrenamiento y se devuelve a setup
                msg = String()
                msg.data = self.state
                self.pub_state.publish(msg)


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