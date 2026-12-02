#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32


class ObstacleDetectorNode(Node):
    def __init__(self):
        super().__init__('obstacle_detector_node')

        # Parámetros configurables
        self.declare_parameter('safe_distance_m', 0.80)     # Distancia de alerta (metros)
        self.declare_parameter('fov_half_angle_deg', 30.0)  # Cono frontal: +/- 30 grados
        self.declare_parameter('front_offset_deg', 180.0)     # Cambiar a 180.0 si el frente queda invertido
        self.declare_parameter('min_valid_range_m', 0.15)   # Ignora rebotes del propio chasis
        self.declare_parameter('min_points', 3)             # Puntos mínimos para confirmar obstáculo

        self.safe_distance = self.get_parameter('safe_distance_m').value
        self.fov_half_rad = math.radians(self.get_parameter('fov_half_angle_deg').value)
        self.front_offset_rad = math.radians(self.get_parameter('front_offset_deg').value)
        self.min_valid_range = self.get_parameter('min_valid_range_m').value
        self.min_points = self.get_parameter('min_points').value

        # Suscriptor al LiDAR (QoS para sensores)
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        # Publicadores de salida
        self.obstacle_pub = self.create_publisher(Bool, '/obstacle_detected', 10)
        self.dist_pub = self.create_publisher(Float32, '/obstacle_min_distance', 10)

        self.last_state = None
        self.get_logger().info(
            f'Nodo detector de obstáculos iniciado | Distancia segura: {self.safe_distance} m | '
            f'Cono frontal: +/-{math.degrees(self.fov_half_rad):.0f}°'
        )

    def scan_callback(self, msg: LaserScan):
        min_front_dist = float('inf')
        close_points = 0

        for i, r in enumerate(msg.ranges):
            # Filtrar lecturas inválidas o fuera de rango útil
            if math.isnan(r) or math.isinf(r):
                continue
            if r < max(msg.range_min, self.min_valid_range) or r > msg.range_max:
                continue

            # Calcular ángulo del haz y normalizar a [-pi, pi]
            raw_angle = msg.angle_min + (i * msg.angle_increment) - self.front_offset_rad
            angle = math.atan2(math.sin(raw_angle), math.cos(raw_angle))

            # Evaluar únicamente el cono frontal
            if abs(angle) <= self.fov_half_rad:
                if r < min_front_dist:
                    min_front_dist = r
                if r < self.safe_distance:
                    close_points += 1

        obstacle_detected = close_points >= self.min_points

        # Publicar estado booleano
        bool_msg = Bool()
        bool_msg.data = obstacle_detected
        self.obstacle_pub.publish(bool_msg)

        # Publicar distancia mínima frontal (-1.0 si no hay objetos dentro del rango)
        dist_msg = Float32()
        dist_msg.data = float(min_front_dist) if not math.isinf(min_front_dist) else -1.0
        self.dist_pub.publish(dist_msg)

        # Mostrar aviso en consola solo cuando cambia el estado
        if obstacle_detected != self.last_state:
            if obstacle_detected:
                self.get_logger().warn(
                    f'OBSTÁCULO DETECTADO a {min_front_dist:.2f} m ({close_points} puntos)'
                )
            else:
                self.get_logger().info('Camino despejado.')
            self.last_state = obstacle_detected


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
