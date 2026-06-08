#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np
import tf_transformations

from visualization_msgs.msg import Marker
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState, Imu

class EduInterfaceRvizRos2(Node):

    def __init__(self):  
        super().__init__('edu_interface_rviz')
        self.rate_hz = 100.0
        self.z = 0.284

        # Inicialización segura de la IMU (evita cuaternión 0,0,0,0 inicial)
        self.imu_data = Imu()
        self.imu_data.orientation.w = 1.0

        # --- Suscriptores ---
        self.lpms_sub = self.create_subscription(
            Imu, "imu", self.imu_callback, 10)
        
        # Conectado al tópico que publica tu nuevo nodo de control
        self.dis_sub = self.create_subscription(
            JointState, "interface_state", self.dis_callback, 10)

        # --- Publicadores de Marcadores (Markers) ---
        self.marker_base_frame_pub = self.create_publisher(Marker, "/base_frame", 2)
        self.marker_pub = self.create_publisher(Marker, "/body_frame", 2)
        self.marker_tool_pub = self.create_publisher(Marker, "/tool_frame", 2)

        # --- Configuración Estática de los Marcadores MESH ---
        # Base Frame (base.dae)
        self.marker3 = Marker()
        self.marker3.header.frame_id = "world"
        self.marker3.ns = ""
        self.marker3.type = Marker.MESH_RESOURCE
        self.marker3.id = 0
        self.marker3.action = Marker.ADD
        self.marker3.mesh_resource = "package://edu_interface/description/meshes/visual/base.dae"
        self.marker3.mesh_use_embedded_materials = True
        self.marker3.scale.x = 1.0
        self.marker3.scale.y = 1.0
        self.marker3.scale.z = 1.0

        # Body Frame (body.dae)
        self.marker = Marker()
        self.marker.header.frame_id = "world"
        self.marker.ns = ""
        self.marker.type = Marker.MESH_RESOURCE
        self.marker.id = 0
        self.marker.action = Marker.ADD
        self.marker.mesh_resource = "package://edu_interface/description/meshes/visual/body.dae"
        self.marker.mesh_use_embedded_materials = True
        self.marker.scale.x = 1.0
        self.marker.scale.y = 1.0
        self.marker.scale.z = 1.0

        # Tool Frame (tool.dae)
        self.marker2 = Marker()
        self.marker2.header.frame_id = "world"
        self.marker2.ns = ""
        self.marker2.type = Marker.MESH_RESOURCE
        self.marker2.id = 0
        self.marker2.action = Marker.ADD
        self.marker2.mesh_resource = "package://edu_interface/description/meshes/visual/tool.dae"
        self.marker2.mesh_use_embedded_materials = True
        self.marker2.scale.x = 1.0
        self.marker2.scale.y = 1.0
        self.marker2.scale.z = 1.0

        # Poses auxiliares para transformaciones algebraicas
        self.pose1 = Pose()
        self.pose2 = Pose()

        # Bucle periódico de ROS 2 (100 Hz)
        self.timer = self.create_timer(1.0 / self.rate_hz, self.update_visuals)
        self.get_logger().info("Nodo de visualización RViz (Marcadores) iniciado correctamente.")

    def imu_callback(self, msg: Imu):
        self.imu_data = msg

    def dis_callback(self, msg: JointState):
        # Lógica original de desplazamiento en Z basada en la posición de la herramienta
        self.z = 0.144 + msg.position[0]
    
    def update_visuals(self):
        now = self.get_clock().now().to_msg()

        # 1. Procesar y publicar Base Frame
        self.marker3.header.stamp = now
        self.marker3.pose.position.x = 0.0
        self.marker3.pose.position.y = 0.0
        self.marker3.pose.position.z = 0.0
        self.marker3.pose.orientation.x = 0.0
        self.marker3.pose.orientation.y = 0.0
        self.marker3.pose.orientation.z = 0.0
        self.marker3.pose.orientation.w = 1.0
        self.marker_base_frame_pub.publish(self.marker3)
        
        # 2. Procesar y publicar Body Frame (Orientado por la IMU)
        self.marker.header.stamp = now
        self.marker.pose.position.x = 0.0
        self.marker.pose.position.y = 0.0
        self.marker.pose.position.z = 0.0
        self.marker.pose.orientation.x = self.imu_data.orientation.x
        self.marker.pose.orientation.y = self.imu_data.orientation.y
        self.marker.pose.orientation.z = self.imu_data.orientation.z
        self.marker.pose.orientation.w = self.imu_data.orientation.w
        self.marker_pub.publish(self.marker)

        # 3. Procesar Tool Frame (Cálculo de Matriz Homogénea Original)
        self.pose1 = self.marker.pose
        self.pose2.position.y = self.z
        self.pose2.orientation.w = 1.0

        # Matriz de transformación de la Pose 1 (Body)
        pose1_matrix = tf_transformations.quaternion_matrix([
            self.pose1.orientation.x,
            self.pose1.orientation.y,
            self.pose1.orientation.z,
            self.pose1.orientation.w
        ])
        pose1_matrix[0, 3] = self.pose1.position.x
        pose1_matrix[1, 3] = self.pose1.position.y
        pose1_matrix[2, 3] = self.pose1.position.z

        # Matriz de transformación de la Pose 2 (Tool offset)
        pose2_matrix = tf_transformations.quaternion_matrix([
            self.pose2.orientation.x,
            self.pose2.orientation.y,
            self.pose2.orientation.z,
            self.pose2.orientation.w
        ])
        pose2_matrix[0, 3] = self.pose2.position.x
        pose2_matrix[1, 3] = self.pose2.position.y
        pose2_matrix[2, 3] = self.pose2.position.z

        # Multiplicación de matrices (Composición de transformaciones)
        transformed_matrix = np.dot(pose1_matrix, pose2_matrix)

        # Extraer posición resultante
        self.marker2.header.stamp = now
        self.marker2.pose.position.x = transformed_matrix[0, 3]
        self.marker2.pose.position.y = transformed_matrix[1, 3]
        self.marker2.pose.position.z = transformed_matrix[2, 3]

        # Extraer cuaternión resultante de la rotación combinada
        quaternion = tf_transformations.quaternion_from_matrix(transformed_matrix)
        self.marker2.pose.orientation.x = quaternion[0]
        self.marker2.pose.orientation.y = quaternion[1]
        self.marker2.pose.orientation.z = quaternion[2]
        self.marker2.pose.orientation.w = quaternion[3]

        self.marker_tool_pub.publish(self.marker2)

def main(args=None):
    rclpy.init(args=args)
    node = EduInterfaceRvizRos2()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()