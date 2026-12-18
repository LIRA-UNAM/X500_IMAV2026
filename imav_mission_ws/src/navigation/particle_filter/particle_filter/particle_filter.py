#!/usr/bin/env python3
import math
import random
import os
import yaml

import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseArray, Pose, Point, Quaternion
from visualization_msgs.msg import Marker, MarkerArray


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Quaternion:
    """Convierte ángulos de Euler (roll, pitch, yaw) [rad] a cuaternión."""
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


def yaw_to_quaternion(yaw: float) -> Quaternion:
    """Convierte un ángulo yaw [rad] en un cuaternión (rotación en Z)."""
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q

def predict(particles, landmarks):
    predictions = []
    
    for x, y, z, theta in particles:
        obs = {}
        for lm in landmarks:
            dx = lm['x'] - x
            dy = lm['y'] - y
            dz = lm['z'] - z

            d_xy = math.hypot(dx, dy)
            r = math.hypot(d_xy, dz)

            pan = math.atan2(dy, dx) - theta
            pan = math.atan2(math.sin(pan), math.cos(pan))  # normaliza a [-pi, pi]
            tilt = math.atan2(dz, d_xy)

            obs[lm['id']] = (r, pan, tilt)
        predictions.append(obs)
        
    return predictions
        
class ParticleFilterNode(Node):

    def __init__(self):
        super().__init__('particle_filter')

        # Map
        default_map = os.path.join(
            get_package_share_directory('config_files'), 'maps', 'lira.yaml'
        )
        self.declare_parameter('map_file', default_map)
        map_file = str(self.get_parameter('map_file').value)
        self.map_name = ''
        self.frame_id = 'pumas_map'
        self.x_min = 0.0
        self.x_max = 0.0
        self.y_min = 0.0
        self.y_max = 0.0
        self.z_min = 0.0
        self.z_max = 0.0
        self.landmarks = []
        self.read_yaml(map_file)

        # Particles
        self.declare_parameter('num_particles', 500)
        self.num_particles = int(self.get_parameter('num_particles').value)

        # Estado del filtro: cada partícula es [x, y, z, theta]
        self.particles = []
        self.weights = []

        # Publicadores
        self.particles_pub = self.create_publisher(PoseArray, '/particles', 10)
        self.arucos_pub = self.create_publisher(PoseArray, '/aruco_map/poses', 10)
        self.markers_pub = self.create_publisher(MarkerArray, '/aruco_map/markers', 10)

        # Inicializar nube de partículas y publicar todo periódicamente para RViz
        self.init_particles()
        self.predictions = predict(self.particles, self.landmarks)
        self.log_predictions(max_particles=1)
        self.pub_timer = self.create_timer(0.5, self.publish_all)

        self.get_logger().info(
            f'Nube inicializada con {self.num_particles} partículas en "{self.frame_id}".'
        )

    def log_predictions(self, max_particles: int = 3):
        for i in range(min(max_particles, len(self.particles))):
            x, y, z, theta = self.particles[i]
            lines = [
                f'\nPartícula {i} | pose=({x:.2f}, {y:.2f}, {z:.2f}) '
                f'theta={theta:.3f} rad'
            ]
            for lm_id, (r, pan, tilt) in self.predictions[i].items():
                lines.append(
                    f'  {lm_id}: r={r:.2f} m | '
                    f'pan={pan:.3f} rad | '
                    f'tilt={tilt:.3f} rad'
                )
            self.get_logger().info('\n'.join(lines))

    def read_yaml(self, config_file: str):
        with open(config_file, 'r') as file:
            data = yaml.safe_load(file)

        self.map_name = str(data.get('name', 'mapa'))
        self.frame_id = str(data.get('frame_id', 'pumas_map'))

        field = data['field']
        self.x_min = float(field['x_min'])
        self.x_max = float(field['x_max'])
        self.y_min = float(field['y_min'])
        self.y_max = float(field['y_max'])
        self.z_min = float(field.get('z_min', 0.0))
        self.z_max = float(field.get('z_max', 2.5))

        self.landmarks = []
        for lm in data.get('landmarks', []):
            self.landmarks.append({
                'id': str(lm['id']),
                'x': float(lm['x']),
                'y': float(lm['y']),
                'z': float(lm.get('z', 0.0)),
                'roll': float(lm.get('roll', 0.0)),
                'pitch': float(lm.get('pitch', 0.0)),
                'yaw': float(lm.get('yaw', 0.0)),
            })

    def init_particles(self):
        """Asigna aleatoriamente N partículas en (x, y, z, theta) dentro del mapa."""
        self.particles = []

        for _ in range(self.num_particles):
            x = random.uniform(self.x_min, self.x_max)
            y = random.uniform(self.y_min, self.y_max)
            z = random.uniform(self.z_min, self.z_max)
            theta = random.uniform(-math.pi, math.pi)

            self.particles.append([x, y, z, theta])

        uniform_weight = 1.0 / self.num_particles
        self.weights = [uniform_weight] * self.num_particles

    def publish_all(self):
        now = self.get_clock().now().to_msg()
        self.publish_particles(now)
        self.publish_aruco_map(now)

    def publish_particles(self, stamp):
        msg = PoseArray()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id

        for x, y, z, theta in self.particles:
            pose = Pose()
            pose.position.x = float(x)
            pose.position.y = float(y)
            pose.position.z = float(z)
            pose.orientation = yaw_to_quaternion(theta)
            msg.poses.append(pose)

        self.particles_pub.publish(msg)

    def publish_aruco_map(self, stamp):
        """Publica el PoseArray de los ArUcos, el rectángulo azul y las etiquetas de ID."""
        pose_array = PoseArray()
        pose_array.header.stamp = stamp
        pose_array.header.frame_id = self.frame_id

        marker_array = MarkerArray()

        for idx, lm in enumerate(self.landmarks):
            pose = Pose()
            pose.position.x = lm['x']
            pose.position.y = lm['y']
            pose.position.z = lm['z']
            pose.orientation = euler_to_quaternion(lm['roll'], lm['pitch'], lm['yaw'])
            pose_array.poses.append(pose)

            # Etiqueta con el ID del ArUco
            txt = Marker()
            txt.header.stamp = stamp
            txt.header.frame_id = self.frame_id
            txt.ns = 'landmark_labels'
            txt.id = idx
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = lm['x']
            txt.pose.position.y = lm['y']
            txt.pose.position.z = lm['z'] + 0.18
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.16
            txt.color.r = 1.0
            txt.color.g = 1.0
            txt.color.b = 1.0
            txt.color.a = 1.0
            txt.text = lm['id']
            marker_array.markers.append(txt)

        # Rectángulo azul del área del mapa en el plano z = 0
        border = Marker()
        border.header.stamp = stamp
        border.header.frame_id = self.frame_id
        border.ns = 'field_bounds'
        border.id = 999
        border.type = Marker.LINE_STRIP
        border.action = Marker.ADD
        border.scale.x = 0.03
        border.color.r = 0.1
        border.color.g = 0.6
        border.color.b = 1.0
        border.color.a = 0.9

        corners = [
            (self.x_min, self.y_min),
            (self.x_max, self.y_min),
            (self.x_max, self.y_max),
            (self.x_min, self.y_max),
            (self.x_min, self.y_min),
        ]
        for cx, cy in corners:
            border.points.append(Point(x=cx, y=cy, z=0.0))
        marker_array.markers.append(border)

        self.arucos_pub.publish(pose_array)
        self.markers_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = ParticleFilterNode()
    rclpy.spin(node)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()