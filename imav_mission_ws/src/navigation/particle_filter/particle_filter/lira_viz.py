#!/usr/bin/env python3
import os
import math
import yaml

import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory

from geometry_msgs.msg import PoseStamped, PoseArray, Pose, Quaternion
from visualization_msgs.msg import Marker, MarkerArray


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Quaternion:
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


class LandmarksVisualizer(Node):
    def __init__(self):
        super().__init__('landmarks_visualizer')

        default_map = os.path.join(
            get_package_share_directory('config_files'), 'maps', 'lira.yaml'
        )
        self.declare_parameter('map_file', default_map)
        self.declare_parameter('publish_hz', 2.0)

        map_file = self.get_parameter('map_file').value
        publish_hz = float(self.get_parameter('publish_hz').value)

        with open(map_file, 'r') as f:
            data = yaml.safe_load(f)

        self.frame_id = data.get('frame_id', 'pumas_map')
        self.field = data.get('field', {})
        self.landmarks = data.get('landmarks', [])

        # Un publisher PoseStamped por cada landmark (/landmarks/aruco0, etc.)
        self.pose_publishers = {}
        for lm in self.landmarks:
            lm_id = str(lm['id'])
            topic = f'/landmarks/{lm_id}'
            self.pose_publishers[lm_id] = self.create_publisher(PoseStamped, topic, 10)
            self.get_logger().info(
                f"Publicando PoseStamped de '{lm_id}' en {topic} "
                f"-> ({lm['x']}, {lm['y']}, {lm['z']}) yaw={lm.get('yaw', 0.0):.2f} rad"
            )

        # Publicadores extra para ver todas las flechas juntas y sus nombres
        self.pose_array_pub = self.create_publisher(PoseArray, '/landmarks/poses', 10)
        self.markers_pub = self.create_publisher(MarkerArray, '/landmarks/labels', 10)

        period = 1.0 / publish_hz if publish_hz > 0.0 else 0.5
        self.timer = self.create_timer(period, self.publish_all)

    def publish_all(self):
        now = self.get_clock().now().to_msg()

        pose_array = PoseArray()
        pose_array.header.stamp = now
        pose_array.header.frame_id = self.frame_id

        marker_array = MarkerArray()

        for idx, lm in enumerate(self.landmarks):
            lm_id = str(lm['id'])
            x = float(lm['x'])
            y = float(lm['y'])
            z = float(lm.get('z', 0.0))
            roll = float(lm.get('roll', 0.0))
            pitch = float(lm.get('pitch', 0.0))
            yaw = float(lm.get('yaw', 0.0))
            q = euler_to_quaternion(roll, pitch, yaw)

            # 1. PoseStamped individual
            ps = PoseStamped()
            ps.header.stamp = now
            ps.header.frame_id = self.frame_id
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.position.z = z
            ps.pose.orientation = q
            self.pose_publishers[lm_id].publish(ps)

            # 2. Agregar al PoseArray general
            pose_array.poses.append(ps.pose)

            # 3. Etiqueta de texto con el ID sobre cada flecha
            txt = Marker()
            txt.header.stamp = now
            txt.header.frame_id = self.frame_id
            txt.ns = 'landmark_labels'
            txt.id = idx
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = x
            txt.pose.position.y = y
            txt.pose.position.z = z + 0.18
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.16
            txt.color.r = 1.0
            txt.color.g = 1.0
            txt.color.b = 1.0
            txt.color.a = 1.0
            txt.text = lm_id
            marker_array.markers.append(txt)

        # 4. Contorno del área del campo (línea en el piso z=0)
        if all(k in self.field for k in ('x_min', 'x_max', 'y_min', 'y_max')):
            border = Marker()
            border.header.stamp = now
            border.header.frame_id = self.frame_id
            border.ns = 'field_bounds'
            border.id = 999
            border.type = Marker.LINE_STRIP
            border.action = Marker.ADD
            border.scale.x = 0.03
            border.color.r = 0.2
            border.color.g = 0.8
            border.color.b = 1.0
            border.color.a = 0.8

            xmin, xmax = float(self.field['x_min']), float(self.field['x_max'])
            ymin, ymax = float(self.field['y_min']), float(self.field['y_max'])
            corners = [(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax), (xmin, ymin)]
            for cx, cy in corners:
                p = Pose().position
                p.x, p.y, p.z = cx, cy, 0.0
                border.points.append(p)
            marker_array.markers.append(border)

        self.pose_array_pub.publish(pose_array)
        self.markers_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = LandmarksVisualizer()
    rclpy.spin(node)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
