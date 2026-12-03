# Nodo de la camara RealSense D435.
# Publica:
#   /camera/color/image   (sensor_msgs/Image, bgr8)
#   /camera/depth/image   (sensor_msgs/Image, 16UC1, en milimetros) -> solo si publicar_profundidad:=true
#   /camera/depth/camera_info (sensor_msgs/CameraInfo) intrinsecos de la profundidad (mismo caso)
#
# Profundidad liviana para la Raspberry (antes: 640x480 a 15 fps = 9.2 MB/s por DDS):
#   se captura a 424x240 (modo nativo de la D435), se toma 1 de cada 'paso_profundidad'
#   pixeles (212x120) y se publica a 'fps_profundidad' (5 Hz)  ->  ~0.25 MB/s.

import cv2
import numpy as np
import pyrealsense2 as rs
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


class CameraNode(Node):
    def __init__(self):
        super().__init__("realsense_node")

        self.declare_parameter("ancho", 640)
        self.declare_parameter("alto", 480)
        self.declare_parameter("fps", 15)
        self.declare_parameter("ancho_publicado", 320)
        self.declare_parameter("publicar_profundidad", False)
        self.declare_parameter("ancho_profundidad", 424)   # modos D435: 424x240, 480x270, 640x360, 640x480...
        self.declare_parameter("alto_profundidad", 240)
        self.declare_parameter("paso_profundidad", 2)      # se publica 1 de cada N pixeles (1 = completa)
        self.declare_parameter("fps_profundidad", 5.0)     # Hz de publicacion de la profundidad

        ancho = int(self.get_parameter("ancho").value)
        alto = int(self.get_parameter("alto").value)
        fps = int(self.get_parameter("fps").value)
        anch_pub = int(self.get_parameter("ancho_publicado").value)
        self.tam_pub = None
        if 0 < anch_pub < ancho:
            self.tam_pub = (anch_pub, int(round(alto * anch_pub / ancho)))
        self.con_profundidad = bool(self.get_parameter("publicar_profundidad").value)
        ancho_p = int(self.get_parameter("ancho_profundidad").value)
        alto_p = int(self.get_parameter("alto_profundidad").value)
        self.paso_p = max(1, int(self.get_parameter("paso_profundidad").value))
        fps_p = float(self.get_parameter("fps_profundidad").value)
        # se publica la profundidad 1 de cada 'cada_n' frames de color
        self.cada_n = max(1, int(round(fps / fps_p))) if fps_p > 0 else 1
        self.n_frames = 0

        self.color_publisher = self.create_publisher(Image, "/camera/color/image", qos_profile_sensor_data)
        self.depth_publisher = None
        self.info_publisher = None
        if self.con_profundidad:
            self.depth_publisher = self.create_publisher(Image, "/camera/depth/image", qos_profile_sensor_data)
            self.info_publisher = self.create_publisher(CameraInfo, "/camera/depth/camera_info", qos_profile_sensor_data)

        # Configuracion de RealSense
        self.pipeline = rs.pipeline()
        config = rs.config()
        config.enable_stream(rs.stream.color, ancho, alto, rs.format.bgr8, fps)
        if self.con_profundidad:
            config.enable_stream(rs.stream.depth, ancho_p, alto_p, rs.format.z16, fps)
        perfil = self.pipeline.start(config)
        self.depth_info = None
        if self.con_profundidad:
            self.depth_info = camera_info_profundidad(perfil, self.paso_p)
            if self.depth_info is None:
                self.get_logger().warn("No se pudieron leer los intrinsecos de profundidad")

        # Se revisa el doble de rapido que los fps; poll_for_frames no bloquea.
        self.timer = self.create_timer(1.0 / (2.0 * fps), self.publicar_frames)
        self.ultimo_color = -1

        self.get_logger().info(
            f"Nodo de camara iniciado: {ancho}x{alto} @ {fps} fps, profundidad="
            + (f"{ancho_p // self.paso_p}x{alto_p // self.paso_p} @ {fps / self.cada_n:.1f} Hz"
               if self.con_profundidad else "no"))

    def publicar_frames(self):
        frames = self.pipeline.poll_for_frames()
        if not frames:
            return
        color_frame = frames.get_color_frame()
        if not color_frame:
            return
        n = color_frame.get_frame_number()
        if n == self.ultimo_color:
            return
        self.ultimo_color = n

        stamp = self.get_clock().now().to_msg()

        color_image = np.asanyarray(color_frame.get_data())
        if self.tam_pub is not None:
            color_image = cv2.resize(color_image, self.tam_pub, interpolation=cv2.INTER_AREA)
        color_msg = cv2_to_imgmsg(color_image, encoding="bgr8")
        color_msg.header.stamp = stamp
        color_msg.header.frame_id = "camera_color_optical_frame"
        self.color_publisher.publish(color_msg)

        # Profundidad solo si esta activada, alguien la escucha y toca en este frame
        self.n_frames += 1
        if (self.depth_publisher is not None and (self.n_frames - 1) % self.cada_n == 0
                and self.depth_publisher.get_subscription_count() > 0):
            depth_frame = frames.get_depth_frame()
            if depth_frame:
                prof = np.asanyarray(depth_frame.get_data())
                if self.paso_p > 1:
                    prof = prof[::self.paso_p, ::self.paso_p]
                depth_msg = cv2_to_imgmsg_16uc1(prof)
                depth_msg.header.stamp = stamp
                depth_msg.header.frame_id = "camera_depth_optical_frame"
                self.depth_publisher.publish(depth_msg)
                if self.depth_info is not None:
                    self.depth_info.header = depth_msg.header
                    self.info_publisher.publish(self.depth_info)

    def destroy_node(self):
        try:
            self.pipeline.stop()
        except RuntimeError:
            pass
        super().destroy_node()

def camera_info_profundidad(perfil, paso=1):
    """
    CameraInfo con los intrinsecos reales del stream de profundidad (None si falla),
    ajustados a la imagen publicada (1 de cada 'paso' pixeles: u' = u / paso).
    """
    try:
        intr = perfil.get_stream(rs.stream.depth).as_video_stream_profile().get_intrinsics()
    except (AttributeError, RuntimeError):
        return None
    fx, fy, cx, cy = (float(v) / paso for v in (intr.fx, intr.fy, intr.ppx, intr.ppy))
    info = CameraInfo()
    info.width = (int(intr.width) + paso - 1) // paso
    info.height = (int(intr.height) + paso - 1) // paso
    info.distortion_model = "plumb_bob"
    info.d = [float(c) for c in getattr(intr, "coeffs", [0.0] * 5)]
    info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return info


def cv2_to_imgmsg(cv_img: np.ndarray, encoding: str = "bgr8") -> Image:
    cv_img = np.ascontiguousarray(cv_img)
    msg = Image()
    msg.height, msg.width = cv_img.shape[:2]
    msg.encoding = encoding
    msg.is_bigendian = 0
    msg.step = cv_img.strides[0]
    msg.data = cv_img.tobytes()
    return msg


def cv2_to_imgmsg_16uc1(cv_img: np.ndarray) -> Image:
    if cv_img.dtype != np.uint16:
        cv_img = cv_img.astype(np.uint16)
    cv_img = np.ascontiguousarray(cv_img)
    msg = Image()
    msg.height, msg.width = cv_img.shape[:2]
    msg.encoding = "16UC1"
    msg.is_bigendian = 0
    msg.step = cv_img.strides[0]
    msg.data = cv_img.tobytes()
    return msg


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()