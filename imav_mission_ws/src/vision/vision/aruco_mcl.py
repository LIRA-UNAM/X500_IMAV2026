#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node

import cv2
import numpy as np

from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import Pose
from std_msgs.msg import Header
from pumas_vision_msgs.msg import VisionObjectArray, VisionObject


class ArucoDetector(Node):
    def __init__(self):
        super().__init__('aruco_detector')

        # Parámetros configurables
        self.declare_parameter('image_topic', '/camera/color/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('aruco_dictionary', 'DICT_5X5_1000')
        self.declare_parameter('marker_size_m', 0.13)  # tamaño real del marcador [m]

        img_topic = self.get_parameter('image_topic').get_parameter_value().string_value
        caminfo_topic = self.get_parameter('camera_info_topic').get_parameter_value().string_value
        self.marker_size = float(self.get_parameter('marker_size_m').get_parameter_value().double_value)
        dict_name = self.get_parameter('aruco_dictionary').get_parameter_value().string_value

        # Diccionario ArUco
        try:
            dict_id = getattr(cv2.aruco, dict_name)
        except AttributeError:
            self.get_logger().warn(f'Diccionario {dict_name} no válido, usando DICT_5X5_1000')
            dict_id = cv2.aruco.DICT_5X5_1000

        self.aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)

        # DetectorParameters (compatibilidad con OpenCV de Ubuntu)
        if hasattr(cv2.aruco, 'DetectorParameters_create'):
            self.aruco_params = cv2.aruco.DetectorParameters_create()
        else:
            self.aruco_params = cv2.aruco.DetectorParameters()

        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
        else:
            self.detector = None

        # Bridge
        self.bridge = CvBridge()

        # Intrínsecos (llenados al recibir CameraInfo)
        self.K = None
        self.D = None

        # Suscriptores
        self.create_subscription(Image, img_topic, self.image_cb, 10)
        self.create_subscription(CameraInfo, caminfo_topic, self.camera_info_cb, 10)

        # Publicadores
        self.pose_pub = self.create_publisher(VisionObjectArray, 'aruco/detected_landmarks', 10)
        self.spherical_pub = self.create_publisher(VisionObjectArray, 'aruco/spherical_landmarks', 10)
        self.anno_pub = self.create_publisher(Image, 'aruco/image_annotated', 10)

        self.get_logger().info(f'Escuchando imagen en: {img_topic}')
        self.get_logger().info(f'Escuchando camera_info en: {caminfo_topic}')
        self.get_logger().info(f'Diccionario ArUco: {dict_name}')
        self.get_logger().info(f'Tamaño de marcador: {self.marker_size} m')

    def camera_info_cb(self, msg: CameraInfo):
        self.K = np.array([
            [611.242940, 0.000000, 639.808340],
            [0.000000, 611.671244, 365.158130],
            [0.000000, 0.000000, 1.000000],
        ], dtype=np.float64)

        self.D = np.array([-0.019997, -0.000005, 0.000000, -0.000461, 0.010922], dtype=np.float64)

    def image_cb(self, msg: Image):
        # Convertir a OpenCV (BGR8)
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(frame)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(frame, self.aruco_dict, parameters=self.aruco_params)

        annotated = frame.copy()
        frame_header = Header(
            stamp=msg.header.stamp,
            frame_id=msg.header.frame_id or 'camera_color_optical_frame'
        )
        poses_msg = VisionObjectArray()
        spherical_msg = VisionObjectArray()

        if ids is not None and len(ids) > 0:
            cv2.aruco.drawDetectedMarkers(annotated, corners, ids)

            if self.K is not None and self.D is not None and self.marker_size > 0:
                half = self.marker_size / 2.0
                obj_points = np.array([
                    [-half,  half, 0],
                    [ half,  half, 0],
                    [ half, -half, 0],
                    [-half, -half, 0]
                ], dtype=np.float32)

                for i in range(len(ids)):
                    marker_id = int(ids[i][0])

                    # Descomenta si solo quieres probar con el marcador 5:
                    # if marker_id != 5:
                    #     continue

                    success, rvec, tvec = cv2.solvePnP(
                        obj_points, corners[i][0], self.K, self.D, flags=cv2.SOLVEPNP_IPPE_SQUARE
                    )
                    if success:
                        cv2.drawFrameAxes(annotated, self.K, self.D, rvec, tvec, self.marker_size * 0.5)

                        # 1. Pose cartesiana original (camera_color_optical_frame)
                        pose = Pose()
                        pose.position.x = float(tvec[0][0])
                        pose.position.y = float(tvec[1][0])
                        pose.position.z = float(tvec[2][0])

                        qx, qy, qz, qw = self.rodrigues_to_quaternion(rvec)
                        pose.orientation.x = qx
                        pose.orientation.y = qy
                        pose.orientation.z = qz
                        pose.orientation.w = qw

                        poses_msg.objs.append(
                            VisionObject(
                                header=frame_header,
                                id=str(marker_id),
                                pose=pose
                            )
                        )

                        # 2. Coordenadas esféricas (r, pan, tilt) para el filtro de partículas
                        r, pan, tilt = self.tvec_to_spherical(tvec)

                        spherical_pose = Pose()
                        spherical_pose.position.x = r
                        spherical_pose.position.y = pan
                        spherical_pose.position.z = tilt
                        spherical_pose.orientation.w = 1.0

                        spherical_msg.objs.append(
                            VisionObject(
                                header=frame_header,
                                id=f'aruco{marker_id}',
                                pose=spherical_pose
                            )
                        )

                        self.get_logger().info(
                            f'ID: aruco{marker_id} | r={r:.2f} m | '
                            f'pan={pan:.3f} rad ({math.degrees(pan):.1f}°) | '
                            f'tilt={tilt:.3f} rad ({math.degrees(tilt):.1f}°)'
                        )
            else:
                self.get_logger().warn('Sin intrínsecos o marker_size inválido: no se estima pose.')

        # Publicar poses cartesianas y esféricas (si hubo detecciones)
        if poses_msg.objs:
            self.pose_pub.publish(poses_msg)
        if spherical_msg.objs:
            self.spherical_pub.publish(spherical_msg)

        # Publicar imagen anotada
        self.anno_pub.publish(self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8'))

    @staticmethod
    def tvec_to_spherical(tvec):
        """Convierte tvec [x, y, z] en camera_color_optical_frame a (r, pan, tilt).

        Optical frame: +X derecha, +Y abajo, +Z adelante.
        Salida compatible con ROS body frame:
          r    [m]   : distancia 3D al marcador
          pan  [rad] : ángulo horizontal en [-pi, pi] (+ izquierda, - derecha)
          tilt [rad] : ángulo vertical en [-pi/2, pi/2] (+ arriba, - abajo)
        """
        x, y, z = map(float, np.ravel(tvec))
        r = math.sqrt(x * x + y * y + z * z)
        pan = math.atan2(-x, z)
        tilt = math.atan2(-y, math.hypot(x, z))
        return r, pan, tilt

    @staticmethod
    def rodrigues_to_quaternion(rvec):
        R, _ = cv2.Rodrigues(rvec.astype(np.float64))
        tr = R[0, 0] + R[1, 1] + R[2, 2]
        qw = np.sqrt(max(0.0, 1.0 + tr)) / 2.0
        qx = (R[2, 1] - R[1, 2]) / (4.0 * qw + 1e-12)
        qy = (R[0, 2] - R[2, 0]) / (4.0 * qw + 1e-12)
        qz = (R[1, 0] - R[0, 1]) / (4.0 * qw + 1e-12)
        return float(qx), float(qy), float(qz), float(qw)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
