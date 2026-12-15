import os
import math
import time
import random
import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_share_directory

from geometry_msgs.msg import PoseArray, Pose, Quaternion, PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster, TransformException, LookupException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

# Mensaje con: geometry_msgs/Vector3[] landmarks (x=pan, y=tilt, z=0.0)
from localization_msg.msg import Vector3Array


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def angle_diff(a: float, b: float) -> float:
    """Diferencia angular normalizada en [-pi, pi]."""
    d = a - b
    return math.atan2(math.sin(d), math.cos(d))


def get_yaw_from_quaternion(q) -> float:
    """Convierte cuaternión a yaw [rad]."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class ParticleFilterNode(Node):

    def __init__(self):
        super().__init__('particle_filter')

        self._declare_parameters()

        # Estado de odometría (pumas_odom -> pumas_base_link)
        self.current_odom_pose = [0.0, 0.0, 0.0]  # [x, y, yaw]
        self.current_z = 0.0
        self.last_odom_pose = None
        self.last_odom_time = None
        self.is_moving = False

        # Cargar mapa YAML
        self.map_landmarks = {}
        self.flat_landmarks = []  # Lista de tuplas (x, y, z)
        map_file = self.get_parameter('map_file').value
        self.read_yaml(map_file)

        # Pose estimada inicial (centro del mapa hasta converger)
        self.best_x = 0.5 * (self.FIELD_X_MIN + self.FIELD_X_MAX)
        self.best_y = 0.5 * (self.FIELD_Y_MIN + self.FIELD_Y_MAX)
        self.best_theta = 0.0

        # TF2: escucha pumas_odom -> pumas_base_link y publica pumas_map -> pumas_odom
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Publishers
        self.pose_pub = self.create_publisher(PoseStamped, '/estimated_pose', 10)
        self.particles_pub = self.create_publisher(PoseArray, '/particles', 10)

        # Partículas y pesos
        self.particles = []
        self.weights = []
        self.particle_scores = []
        self.latest_observations = []  # Lista de tuplas (pan, tilt)

        # Variables de fusión Kalman
        self.kf_gain = (0.0, 0.0, 0.0)
        self.kf_var = (0.0, 0.0, 0.0)

        # Throttle para evitar acumulación en executor de un solo hilo
        max_hz = self.get_parameter('max_observation_hz').value
        self.min_obs_interval = 1.0 / max_hz if max_hz > 0 else 0.0
        self.last_obs_process_time = 0.0

        # Inicialización global uniforme en todo el mapa
        self.init_particles()
        self.get_logger().info(
            f"ParticleFilter iniciado ({self.num_particles} partículas) en marco '{self.map_frame}'."
        )

        # Timers y Suscripciones
        self.tf_broadcast_timer = self.create_timer(
            self.tf_broadcast_period, self.publish_tf_continuous
        )
        self.motion_timer = self.create_timer(
            self.motion_timer_period, self.tf_callback
        )
        self.obs_sub = self.create_subscription(
            Vector3Array,
            self.landmarks_topic,
            self.observation_callback,
            qos_profile_sensor_data
        )

    def _param(self, name, default):
        self.declare_parameter(name, default)
        return self.get_parameter(name).value

    def _declare_parameters(self):
        # Archivos y tópicos / marcos TF
        self.declare_parameter(
            'map_file',
            os.path.join(get_package_share_directory('config_files'), 'maps', 'drone_map.yaml')
        )
        self.declare_parameter('max_observation_hz', 10.0)

        self.map_frame = self._param('map_frame', 'pumas_map')
        self.odom_frame = self._param('odom_frame', 'pumas_odom')
        self.base_frame = self._param('base_frame', 'pumas_base_link')
        self.landmarks_topic = self._param('landmarks_topic', '/vision/landmarks')

        # Geometría de cámara / observación (pan y tilt)
        self.fov_pan_rad = math.radians(self._param('fov_pan_deg', 95.0))
        self.fov_tilt_rad = math.radians(self._param('fov_tilt_deg', 90.0))
        self.camera_pitch_rad = math.radians(self._param('camera_pitch_deg', 0.0))
        self.sigma_pan = math.radians(self._param('sigma_pan_deg', 4.0))
        self.sigma_tilt = math.radians(self._param('sigma_tilt_deg', 5.0))
        self.use_tilt = self._param('use_tilt', True)
        self.association_gate_sigma = self._param('association_gate_sigma', 3.5)

        # Timers
        self.tf_broadcast_period = self._param('tf_broadcast_period', 0.05)  # 20 Hz
        self.motion_timer_period = self._param('motion_timer_period', 0.10)  # 10 Hz

        # Modelo de movimiento odométrico
        self.alphas = self._param('motion_alphas', [0.002, 0.002, 0.005, 0.002])
        self.motion_trans_threshold = self._param('motion_trans_threshold', 0.01)
        self.motion_rot_threshold = self._param('motion_rot_threshold', 0.02)
        self.min_dt = self._param('min_dt', 1e-4)
        self.delta_trans_epsilon = self._param('delta_trans_epsilon', 0.001)
        self.field_margin = self._param('field_margin', 0.15)

        # Fusión Kalman
        self.kf_epsilon = self._param('kf_epsilon', 1e-6)
        self.min_variance_xy = self._param('min_variance_xy', 1e-4)
        self.min_variance_theta = math.radians(self._param('min_variance_theta_deg', 1.0)) ** 2

        # Partículas y remuestreo
        self.num_particles = self._param('num_particles', 800)
        self.min_landmarks_for_correction = self._param('min_landmarks_for_correction', 1)
        self.divergence_weight_threshold = self._param('divergence_weight_threshold', 1e-5)
        self.random_injection_fraction = self._param('random_injection_fraction', 0.15)
        self.neff_resample_fraction = self._param('neff_resample_fraction', 0.5)
        self.weight_smoothing_alpha = self._param('weight_smoothing_alpha', 0.6)
        self.weight_sum_epsilon = self._param('weight_sum_epsilon', 1e-8)

        self.elite_fraction = self._param('elite_fraction', 0.03)
        self.jitter_xy_still = self._param('jitter_xy_still', 0.015)
        self.jitter_theta_still = self._param('jitter_theta_still', 0.02)
        self.jitter_xy_moving = self._param('jitter_xy_moving', 0.02)
        self.jitter_theta_moving = self._param('jitter_theta_moving', 0.02)

        # Función de similitud
        self.no_prediction_weight = self._param('no_prediction_weight', 1e-8)
        self.no_match_weight = self._param('no_match_weight', 1e-6)
        self.miss_penalty_free_count = self._param('miss_penalty_free_count', 1)
        self.miss_penalty_base = self._param('miss_penalty_base', 0.45)
        self.false_positive_free_count = self._param('false_positive_free_count', 2)
        self.false_positive_penalty_base = self._param('false_positive_penalty_base', 0.35)
        self.weight_clip_min = self._param('weight_clip_min', 1e-10)
        self.weight_clip_max = self._param('weight_clip_max', 1.0)

        self.callback_duration_warn_threshold = self._param('callback_duration_warn_threshold', 0.08)

    # ----------- LECTURA DE MAPA E INICIALIZACIÓN GLOBAL -----------------
    def read_yaml(self, config_file: str):
        with open(config_file, 'r') as file:
            configs = yaml.safe_load(file)

        self.map_name = configs.get('name', 'pumas_map')
        self.FIELD_X_MIN = float(configs['field']['x_min'])
        self.FIELD_X_MAX = float(configs['field']['x_max'])
        self.FIELD_Y_MIN = float(configs['field']['y_min'])
        self.FIELD_Y_MAX = float(configs['field']['y_max'])

        self.flat_landmarks = []
        for _, landmark in configs.get('landmarks', {}).items():
            lm_id = landmark.get('id', 0)
            self.map_landmarks[lm_id] = []
            for point in landmark.get('points', []):
                px = float(point[0])
                py = float(point[1])
                pz = float(point[2]) if len(point) >= 3 else 0.0
                self.map_landmarks[lm_id].append((px, py, pz))
                self.flat_landmarks.append((px, py, pz))

    def init_particles(self):
        """Inicialización uniforme global: el dron puede empezar en cualquier punto del mapa."""
        self.particles = [
            [
                random.uniform(self.FIELD_X_MIN, self.FIELD_X_MAX),
                random.uniform(self.FIELD_Y_MIN, self.FIELD_Y_MAX),
                random.uniform(-math.pi, math.pi),
            ]
            for _ in range(self.num_particles)
        ]
        uniform_w = 1.0 / self.num_particles
        self.weights = [uniform_w] * self.num_particles
        self.particle_scores = [uniform_w] * self.num_particles

    # ----------- FUSIÓN KALMAN (predicción vs medición) ------------------
    def weighted_circular_mean(self, angles, weights) -> float:
        sin_sum = sum(w * math.sin(a) for a, w in zip(angles, weights))
        cos_sum = sum(w * math.cos(a) for a, w in zip(angles, weights))
        return math.atan2(sin_sum, cos_sum)

    def weighted_mean_and_var(self, particles, weights):
        total_w = sum(weights)
        if total_w <= 0.0:
            total_w = self.kf_epsilon

        mean_x = sum(p[0] * w for p, w in zip(particles, weights)) / total_w
        mean_y = sum(p[1] * w for p, w in zip(particles, weights)) / total_w
        mean_theta = self.weighted_circular_mean([p[2] for p in particles], weights)

        var_x = sum(w * (p[0] - mean_x) ** 2 for p, w in zip(particles, weights)) / total_w
        var_y = sum(w * (p[1] - mean_y) ** 2 for p, w in zip(particles, weights)) / total_w
        var_theta = sum(w * angle_diff(p[2], mean_theta) ** 2 for p, w in zip(particles, weights)) / total_w

        var_x = max(var_x, self.min_variance_xy)
        var_y = max(var_y, self.min_variance_xy)
        var_theta = max(var_theta, self.min_variance_theta)

        return mean_x, mean_y, mean_theta, var_x, var_y, var_theta

    def kalman_fuse_linear(self, pred_mean, pred_var, meas_mean, meas_var):
        k = pred_var / (pred_var + meas_var + self.kf_epsilon)
        fused_mean = pred_mean + k * (meas_mean - pred_mean)
        fused_var = (1.0 - k) * pred_var
        return fused_mean, fused_var, k

    def kalman_fuse_angle(self, pred_mean, pred_var, meas_mean, meas_var):
        innovation = angle_diff(meas_mean, pred_mean)
        k = pred_var / (pred_var + meas_var + self.kf_epsilon)
        fused_mean = angle_diff(pred_mean + k * innovation, 0.0)
        fused_var = (1.0 - k) * pred_var
        return fused_mean, fused_var, k

    def compute_best_pose(self):
        if not self.particles:
            return
        n = len(self.particles)
        if not self.weights or len(self.weights) != n:
            self.weights = [1.0 / n] * n

        uniform_weights = [1.0 / n] * n

        pred_x, pred_y, pred_theta, pred_var_x, pred_var_y, pred_var_theta = \
            self.weighted_mean_and_var(self.particles, uniform_weights)

        meas_x, meas_y, meas_theta, meas_var_x, meas_var_y, meas_var_theta = \
            self.weighted_mean_and_var(self.particles, self.weights)

        self.best_x, var_x, kx = self.kalman_fuse_linear(pred_x, pred_var_x, meas_x, meas_var_x)
        self.best_y, var_y, ky = self.kalman_fuse_linear(pred_y, pred_var_y, meas_y, meas_var_y)
        self.best_theta, var_theta, kth = self.kalman_fuse_angle(
            pred_theta, pred_var_theta, meas_theta, meas_var_theta
        )

        self.kf_gain = (kx, ky, kth)
        self.kf_var = (var_x, var_y, var_theta)

    # ----------- PUBLICACIÓN DE POSE Y TF (pumas_map -> pumas_odom) -------
    def publish_estimated_pose(self):
        msg = PoseStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(self.best_x)
        msg.pose.position.y = float(self.best_y)
        msg.pose.position.z = float(self.current_z)
        msg.pose.orientation = yaw_to_quaternion(self.best_theta)
        self.pose_pub.publish(msg)

    def publish_tf_continuous(self):
        """
        Publica TF: pumas_map -> pumas_odom.
        Como odometría publica pumas_odom -> pumas_base_link con (ox, oy, o_theta),
        calculamos T_map_odom = T_map_base ⊖ T_odom_base para que TF complete
        pumas_map -> pumas_base_link con la pose corregida.
        """
        ox, oy, o_theta = self.current_odom_pose

        map_odom_theta = angle_diff(self.best_theta, o_theta)
        cos_t = math.cos(map_odom_theta)
        sin_t = math.sin(map_odom_theta)

        map_odom_x = self.best_x - (ox * cos_t - oy * sin_t)
        map_odom_y = self.best_y - (ox * sin_t + oy * cos_t)

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.map_frame
        t.child_frame_id = self.odom_frame

        t.transform.translation.x = float(map_odom_x)
        t.transform.translation.y = float(map_odom_y)
        t.transform.translation.z = 0.0
        t.transform.rotation = yaw_to_quaternion(map_odom_theta)

        self.tf_broadcaster.sendTransform(t)

    def publish_particles(self):
        msg = PoseArray()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()

        for p in self.particles:
            pose = Pose()
            pose.position.x = float(p[0])
            pose.position.y = float(p[1])
            pose.position.z = float(self.current_z)
            pose.orientation = yaw_to_quaternion(p[2])
            msg.poses.append(pose)

        self.particles_pub.publish(msg)

    # ----------- MODELO DE MOVIMIENTO (TF pumas_odom -> pumas_base_link) --
    def tf_callback(self):
        try:
            t = self.tf_buffer.lookup_transform(
                self.odom_frame,
                self.base_frame,
                rclpy.time.Time()
            )
            curr_pose = [
                t.transform.translation.x,
                t.transform.translation.y,
                get_yaw_from_quaternion(t.transform.rotation),
            ]
            self.current_z = t.transform.translation.z
        except LookupException:
            self.get_logger().warn(
                f'Esperando transformación TF {self.odom_frame} -> {self.base_frame}...',
                once=True
            )
            return
        except TransformException as ex:
            self.get_logger().error(f'TF2 exception: {ex}')
            return

        self.current_odom_pose = curr_pose
        curr_time = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9

        if self.last_odom_pose is None:
            self.last_odom_pose = curr_pose
            self.last_odom_time = curr_time
            return

        u_t = self.calculate_deltas(curr_pose, self.last_odom_pose)
        delta_rot1, delta_trans_odom, delta_rot2 = u_t

        if delta_trans_odom > self.motion_trans_threshold:
            delta_trans = delta_trans_odom
            self.is_moving = True
        elif abs(angle_diff(delta_rot1 + delta_rot2, 0.0)) > self.motion_rot_threshold:
            delta_trans = 0.0
            self.is_moving = True
        else:
            self.is_moving = False

        if self.is_moving:
            u_t_corrected = (delta_rot1, delta_trans, delta_rot2)
            self.particles = [
                self.sample_motion_model(u_t_corrected, p, self.alphas)
                for p in self.particles
            ]
            self.publish_particles()
            self.compute_best_pose()
            self.publish_estimated_pose()

        self.last_odom_pose = curr_pose
        self.last_odom_time = curr_time

    def calculate_deltas(self, p_curr, p_prev):
        dx = p_curr[0] - p_prev[0]
        dy = p_curr[1] - p_prev[1]
        delta_trans = math.hypot(dx, dy)

        if delta_trans < self.delta_trans_epsilon:
            delta_rot1 = 0.0
        else:
            delta_rot1 = angle_diff(math.atan2(dy, dx), p_prev[2])

        delta_rot2 = angle_diff(angle_diff(p_curr[2], p_prev[2]), delta_rot1)
        return delta_rot1, delta_trans, delta_rot2

    def sample_motion_model(self, u_t, x_prev, a):
        dr1, dt, dr2 = u_t
        s1 = math.sqrt(a[0] * dr1 ** 2 + a[1] * dt ** 2)
        st = math.sqrt(a[2] * dt ** 2 + a[3] * dr1 ** 2 + a[3] * dr2 ** 2)
        s2 = math.sqrt(a[0] * dr2 ** 2 + a[1] * dt ** 2)

        h_dr1 = dr1 - random.gauss(0.0, s1)
        h_dt = dt - random.gauss(0.0, st)
        h_dr2 = dr2 - random.gauss(0.0, s2)

        x_new = x_prev[0] + h_dt * math.cos(x_prev[2] + h_dr1)
        y_new = x_prev[1] + h_dt * math.sin(x_prev[2] + h_dr1)
        theta_new = angle_diff(x_prev[2] + h_dr1 + h_dr2, 0.0)

        x_new = max(self.FIELD_X_MIN - self.field_margin, min(x_new, self.FIELD_X_MAX + self.field_margin))
        y_new = max(self.FIELD_Y_MIN - self.field_margin, min(y_new, self.FIELD_Y_MAX + self.field_margin))
        return [x_new, y_new, theta_new]

    # ----------- MODELO DE OBSERVACIÓN (Vector3[]: pan, tilt, dist=0) ----
    def observation_callback(self, msg):
        t_start = time.time()

        if (t_start - self.last_obs_process_time) < self.min_obs_interval:
            return
        self.last_obs_process_time = t_start

        # Extraer arreglo de Vector3: v.x = pan, v.y = tilt, v.z = distancia (0.0)
        if hasattr(msg, 'landmarks'):
            raw_vectors = msg.landmarks
        elif hasattr(msg, 'vectors'):
            raw_vectors = msg.vectors
        else:
            raw_vectors = []

        # Ordenar por ángulo pan para consistencia
        self.latest_observations = sorted(
            [(float(v.x), float(v.y)) for v in raw_vectors],
            key=lambda obs: obs[0]
        )

        if len(self.latest_observations) < self.min_landmarks_for_correction:
            self.publish_particles()
            self.publish_estimated_pose()
            self._log_callback_duration(t_start)
            return

        # Actualizar pesos de todas las partículas
        new_weights = []
        for idx, p in enumerate(self.particles):
            preds = self.predict_measurements(p)
            instant_weight = self.similarity_function(preds, self.latest_observations)

            if idx < len(self.particle_scores):
                smoothed_weight = (
                    self.weight_smoothing_alpha * self.particle_scores[idx]
                    + (1.0 - self.weight_smoothing_alpha) * instant_weight
                )
            else:
                smoothed_weight = instant_weight

            new_weights.append(smoothed_weight)

        self.particle_scores = new_weights.copy()
        max_weight = max(new_weights)

        # Detección de divergencia: reinyección global uniforme en el mapa
        if max_weight < self.divergence_weight_threshold:
            self.get_logger().warn(
                f"Divergencia detectada (max_weight={max_weight:.6f}). Inyectando partículas globales..."
            )
            num_random = int(self.random_injection_fraction * self.num_particles)
            for i in range(num_random):
                self.particles[i] = [
                    random.uniform(self.FIELD_X_MIN, self.FIELD_X_MAX),
                    random.uniform(self.FIELD_Y_MIN, self.FIELD_Y_MAX),
                    random.uniform(-math.pi, math.pi),
                ]

        # Normalizar pesos
        sum_w = sum(new_weights) + self.weight_sum_epsilon
        self.weights = [w / sum_w for w in new_weights]

        # Calcular Neff y remuestrear si es necesario
        sq_weights = sum(w ** 2 for w in self.weights)
        neff = 1.0 / sq_weights
        if neff < self.num_particles * self.neff_resample_fraction:
            self.resample(robot_is_moving=self.is_moving)

        self.compute_best_pose()
        self.publish_particles()
        self.publish_estimated_pose()
        self._log_callback_duration(t_start)

    def predict_measurements(self, particle):
        """
        Predice (pan, tilt) de cada marca del mapa visible desde la partícula
        considerando la altura actual del dron (self.current_z).
        """
        px, py, p_theta = particle
        pz = self.current_z
        predicted_dets = []

        half_pan = self.fov_pan_rad / 2.0
        half_tilt = self.fov_tilt_rad / 2.0

        for lm_x, lm_y, lm_z in self.flat_landmarks:
            dx = lm_x - px
            dy = lm_y - py
            dz = lm_z - pz
            d_xy = math.hypot(dx, dy)

            pred_pan = angle_diff(math.atan2(dy, dx), p_theta)
            pred_tilt = math.atan2(dz, d_xy) - self.camera_pitch_rad

            if abs(pred_pan) <= half_pan and abs(pred_tilt) <= half_tilt:
                predicted_dets.append((pred_pan, pred_tilt))

        return predicted_dets

    def similarity_function(self, predicted_dets, observations) -> float:
        """
        Asociación 1-a-1 por vecino más cercano en espacio angular normalizado (pan, tilt)
        sin requerir IDs de marca.
        """
        if not observations or not predicted_dets:
            return self.no_prediction_weight

        used_pred_indices = set()
        matched_sq_errors = []

        inv_sigma_pan = 1.0 / self.sigma_pan
        inv_sigma_tilt = 1.0 / self.sigma_tilt
        max_gate_sq = self.association_gate_sigma ** 2

        for obs_pan, obs_tilt in observations:
            best_idx = -1
            best_norm_sq = float('inf')

            for idx, (pred_pan, pred_tilt) in enumerate(predicted_dets):
                if idx in used_pred_indices:
                    continue

                err_pan = angle_diff(obs_pan, pred_pan) * inv_sigma_pan
                if self.use_tilt:
                    err_tilt = angle_diff(obs_tilt, pred_tilt) * inv_sigma_tilt
                    norm_sq = err_pan * err_pan + err_tilt * err_tilt
                else:
                    norm_sq = err_pan * err_pan

                if norm_sq < best_norm_sq:
                    best_norm_sq = norm_sq
                    best_idx = idx

            if best_idx != -1 and best_norm_sq <= max_gate_sq:
                used_pred_indices.add(best_idx)
                matched_sq_errors.append(best_norm_sq)

        if not matched_sq_errors:
            return self.no_match_weight

        num_matches = len(matched_sq_errors)
        num_observations = len(observations)
        num_predictions = len(predicted_dets)

        # Verosimilitud gaussiana conjunta en (pan, tilt)
        avg_log_likelihood = sum(-0.5 * sq_err for sq_err in matched_sq_errors) / num_matches
        quality_score = math.exp(avg_log_likelihood)
        match_success = num_matches / num_observations
        base_weight = quality_score * match_success

        # Penalización por observaciones no asociadas (falsos positivos / mala pose)
        obs_not_matched = num_observations - num_matches
        if obs_not_matched > self.miss_penalty_free_count:
            base_weight *= self.miss_penalty_base ** (obs_not_matched - self.miss_penalty_free_count)

        # Penalización por marcas esperadas que no se vieron
        pred_not_observed = num_predictions - num_matches
        if pred_not_observed > num_observations:
            excess = pred_not_observed - num_observations
            if excess > self.false_positive_free_count:
                base_weight *= self.false_positive_penalty_base ** (excess - self.false_positive_free_count)

        return max(min(base_weight, self.weight_clip_max), self.weight_clip_min)

    # ----------- REMUESTREO LOW-VARIANCE + ELITISMO ----------------------
    def resample(self, robot_is_moving: bool):
        M = len(self.particles)
        best_indices = sorted(range(M), key=lambda k: self.weights[k], reverse=True)
        num_elites = int(M * self.elite_fraction)
        elites = [self.particles[idx] for idx in best_indices[:num_elites]]

        new_particles = []
        r = random.uniform(0.0, 1.0 / M)
        c = self.weights[0]
        i = 0

        jitter_xy = self.jitter_xy_moving if robot_is_moving else self.jitter_xy_still
        jitter_theta = self.jitter_theta_moving if robot_is_moving else self.jitter_theta_still

        for m in range(1, (M - num_elites) + 1):
            U = r + (m - 1) * (1.0 / M)
            while U > c:
                i = (i + 1) % M
                c += self.weights[i]

            p = self.particles[i]
            nx = p[0] + random.gauss(0.0, jitter_xy)
            ny = p[1] + random.gauss(0.0, jitter_xy)
            nt = angle_diff(p[2], random.gauss(0.0, jitter_theta))

            nx = max(self.FIELD_X_MIN - self.field_margin, min(nx, self.FIELD_X_MAX + self.field_margin))
            ny = max(self.FIELD_Y_MIN - self.field_margin, min(ny, self.FIELD_Y_MAX + self.field_margin))
            new_particles.append([nx, ny, nt])

        self.particles = elites + new_particles
        uniform_w = 1.0 / M
        self.weights = [uniform_w] * M
        self.particle_scores = [uniform_w] * M

    def _log_callback_duration(self, t_start: float):
        duration = time.time() - t_start
        if duration > self.callback_duration_warn_threshold:
            self.get_logger().warn(f"Observation callback duration: {duration * 1000:.1f} ms (alto)")


def main(args=None):
    rclpy.init(args=args)
    node = ParticleFilterNode()
    rclpy.spin(node)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()