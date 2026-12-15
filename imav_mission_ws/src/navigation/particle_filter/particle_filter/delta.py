import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from px4_msgs.msg import VehicleOdometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from tf_transformations import quaternion_multiply, euler_from_quaternion

_Q_NED_TO_ENU = (0.70710678, 0.70710678, 0.0, 0.0)
_Q_FRD_TO_FLU = (1.0, 0.0, 0.0, 0.0)


class OdomNode(Node):
    def __init__(self):
        super().__init__('odom_node')

        # Parámetros de umbral para logs de deltas
        self.declare_parameter('distance_threshold', 0.2)
        self.declare_parameter('yaw_threshold', 0.3)
        self.declare_parameter('odom_frame', 'pumas_odom')
        self.declare_parameter('base_frame', 'pumas_base_link')

        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value

        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(
            VehicleOdometry,
            '/fmu/out/vehicle_odometry',
            self.odometry_cb,
            qos_profile
        )

        # Origen inicial para garantizar que pumas_odom empiece en (0, 0, 0)
        self.init_x = None
        self.init_y = None
        self.init_z = None
        self.init_yaw = None

        # Variables previas (en marco local inicializado en cero) para cálculo de deltas
        self.prev_x = None
        self.prev_y = None
        self.prev_z = None
        self.prev_yaw = None

        umbral_dist = self.get_parameter('distance_threshold').value
        umbral_yaw = self.get_parameter('yaw_threshold').value
        self.get_logger().info(
            f"OdomNode iniciado ({self.odom_frame} -> {self.base_frame}). "
            f"Umbrales log -> dist: {umbral_dist} m, yaw: {umbral_yaw} rad"
        )

    def odometry_cb(self, msg: VehicleOdometry):
        # 1. Extraer datos y convertir de NED/FRD (PX4) a ENU/FLU (ROS)
        raw_x = float(msg.position[1])
        raw_y = float(msg.position[0])
        raw_z = float(-msg.position[2])

        if math.isnan(raw_x) or math.isnan(raw_y) or math.isnan(raw_z):
            return

        q_cur = (float(msg.q[1]), float(msg.q[2]), float(msg.q[3]), float(msg.q[0]))
        q_enu = quaternion_multiply(quaternion_multiply(_Q_NED_TO_ENU, q_cur), _Q_FRD_TO_FLU)
        _, _, raw_yaw = euler_from_quaternion(q_enu)

        # 2. Guardar la primera lectura como el cero absoluto de pumas_odom
        if self.init_x is None:
            self.init_x = raw_x
            self.init_y = raw_y
            self.init_z = raw_z
            self.init_yaw = raw_yaw

            self.prev_x = 0.0
            self.prev_y = 0.0
            self.prev_z = 0.0
            self.prev_yaw = 0.0
            self.get_logger().info("Cero de odometría fijado en (0.00, 0.00, 0.00), yaw: 0.00 rad")

        # 3. Calcular pose relativa iniciando en (0, 0, 0, 0)
        dx0 = raw_x - self.init_x
        dy0 = raw_y - self.init_y
        cos_init = math.cos(-self.init_yaw)
        sin_init = math.sin(-self.init_yaw)

        curr_x = dx0 * cos_init - dy0 * sin_init
        curr_y = dx0 * sin_init + dy0 * cos_init
        curr_z = raw_z - self.init_z
        curr_yaw = math.atan2(math.sin(raw_yaw - self.init_yaw), math.cos(raw_yaw - self.init_yaw))

        # 4. Publicar TF continua pumas_odom -> pumas_base_link para el filtro de partículas
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = curr_x
        t.transform.translation.y = curr_y
        t.transform.translation.z = curr_z
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = math.sin(curr_yaw / 2.0)
        t.transform.rotation.w = math.cos(curr_yaw / 2.0)
        self.tf_broadcaster.sendTransform(t)

        # 5. Cálculo e impresión de deltas por umbral (depuración)
        delta_x = curr_x - self.prev_x
        delta_y = curr_y - self.prev_y
        delta_z = curr_z - self.prev_z
        distance = math.sqrt(delta_x**2 + delta_y**2 + delta_z**2)

        delta_yaw = math.atan2(math.sin(curr_yaw - self.prev_yaw), math.cos(curr_yaw - self.prev_yaw))
        abs_delta_yaw = abs(delta_yaw)

        dist_threshold = self.get_parameter('distance_threshold').value
        yaw_threshold = self.get_parameter('yaw_threshold').value

        if distance >= dist_threshold or abs_delta_yaw >= yaw_threshold:
            trigger = "Both" if (distance >= dist_threshold and abs_delta_yaw >= yaw_threshold) else (
                "DISTANCE" if distance >= dist_threshold else "YAW"
            )
            self.get_logger().info(
                f"[{trigger} | Dist: {distance:.3f}m, YAW: {abs_delta_yaw:.3f}rad] "
                f"Deltas -> dx: {delta_x:.4f}m, dy: {delta_y:.4f}m, dz: {delta_z:.4f}m, dyaw: {delta_yaw:.4f}rad"
            )
            self.prev_x = curr_x
            self.prev_y = curr_y
            self.prev_z = curr_z
            self.prev_yaw = curr_yaw


def main(args=None):
    rclpy.init(args=args)
    node = OdomNode()
    rclpy.spin(node)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()