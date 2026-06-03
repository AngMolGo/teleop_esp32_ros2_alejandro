#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray, String
from sensor_msgs.msg import JointState
from controller_manager_msgs.srv import SwitchController
from math import pi

class EduInterfaceControl(Node):
    def __init__(self):
        super().__init__('edu_interface_control')

        # --- Variables de estado y lógica original ---
        self.interface = 'OFF'
        self.force_franka = 0.0
        self.torque_value = 0.0
        
        # Variables de lectura del ODrive
        self.raw_pos = 0.0
        self.vel = 0.0
        self.effort = 0.0
        
        # Variables para el Homing Basado en Tiempo Real (Inmune a Hz)
        self.homing_done = False
        self.odrive_connected = False      
        self.pos_offset = 0.0
        self.last_pos_for_homing = 0.0
        
        self.homing_phase = 0          # Controla en qué etapa del homing estamos
        self.homing_start_time = 0.0   # Cronómetro de inicio
        self.homing_stop_time = 0.0    # Cronómetro de impacto

        # --- Clientes de Servicios (Despertar ODrive) ---
        self.cli_switch = self.create_client(
            SwitchController, '/odrive/controller_manager/switch_controller')

        # --- Suscriptores ---
        self.force_franka_sub = self.create_subscription(
            Float64, 'force_franka', self.force_franka_callback, 10)
            
        self.interface_gui_sub = self.create_subscription(
            String, 'pub_gui', self.interface_gui_callback, 10)
            
        # Leemos el ODrive en su espacio de nombres privado
        self.joint_state_sub = self.create_subscription(
            JointState, '/odrive/joint_states', self.joint_state_callback, 10)

        # --- Publicadores ---
        # Tópico verificado de comandos de esfuerzo del ODrive
        self.effort_cmd_pub = self.create_publisher(
            Float64MultiArray, '/odrive/effort_controller/commands', 10)
            
        # ¡CORRECCIÓN CRUCIAL!: Volvemos a tu tópico original 'interface_state'
        # para que el nodo integrador combine los datos con el Franka sin romper RViz
        self.sensor_msg_pub = self.create_publisher(
            JointState, 'interface_state', 10)

        # --- Despertar el controlador de ODrive de forma segura ---
        self.activate_odrive_controller()

        # --- Bucle de control principal (300 Hz) ---
        self.timer = self.create_timer(1.0 / 300.0, self.update_loop)
        self.get_logger().info('Nodo de Control Iniciado. Esperando que ODrive responda...')

    def activate_odrive_controller(self):
        """Activa el effort_controller en ros2_control de forma asíncrona"""
        if not self.cli_switch.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('¡El administrador del ODrive no responde!')
            return

        req = SwitchController.Request()
        req.activate_controllers = ['effort_controller']
        req.deactivate_controllers = []
        req.strictness = SwitchController.Request.STRICT
        self.cli_switch.call_async(req)

    def interface_gui_callback(self, msg: String):
        self.interface = msg.data

    def force_franka_callback(self, msg: Float64):
        self.force_franka = msg.data
        self.torque_value = 0.0275 * self.force_franka * 0.01

    def joint_state_callback(self, msg):
        if "cart_axis" in msg.name:
            idx = msg.name.index("cart_axis")
            
            if idx < len(msg.position):
                self.raw_pos = msg.position[idx]
                self.odrive_connected = True 
                
            if idx < len(msg.velocity):
                self.vel = msg.velocity[idx]
                
            if idx < len(msg.effort):
                self.effort = msg.effort[idx]

    def publish_effort_command(self, torque: float):
        cmd_msg = Float64MultiArray()
        cmd_msg.data = [torque]
        self.effort_cmd_pub.publish(cmd_msg)

    def process_homing(self):
        """Máquina de estados de Homing basada en tiempo absoluto"""
        if not self.odrive_connected:
            return

        # Obtenemos el tiempo actual de ROS 2 en segundos
        current_time = self.get_clock().now().nanoseconds / 1e9

        # FASE 0: Iniciar el movimiento
        if self.homing_phase == 0:
            self.publish_effort_command(-0.03) 
            self.homing_start_time = current_time
            self.homing_phase = 1
            self.get_logger().info('Homing Fase 1: Motor arrancando (-0.03 Nm)...')
            return

        # FASE 1: Esperar 1.5 segundos reales para asegurar que salió del cero
        if self.homing_phase == 1:
            self.publish_effort_command(-0.03)
            if (current_time - self.homing_start_time) < 1.5:
                self.last_pos_for_homing = self.raw_pos
                return
            else:
                self.homing_phase = 2
                self.get_logger().info('Homing Fase 2: Buscando tope físico...')
                return

        # FASE 2: Detectar el tope físico (congelamiento de posición)
        if self.homing_phase == 2:
            self.publish_effort_command(-0.03)
            
            # Si el motor se mueve menos de 0.002, asumimos que chocó
            if abs(self.raw_pos - self.last_pos_for_homing) < 0.002:
                # Iniciamos el cronómetro de impacto si no estaba iniciado
                if self.homing_stop_time == 0.0:
                    self.homing_stop_time = current_time
                # Si lleva más de 0.5 segundos reales presionado contra el tope
                elif (current_time - self.homing_stop_time) > 0.5:
                    self.publish_effort_command(0.0) 
                    self.pos_offset = self.raw_pos   
                    self.homing_done = True
                    self.get_logger().info('¡Homing completado! Tope detectado. Pasando control.')
            else:
                # Si se sigue moviendo, reseteamos el cronómetro de impacto
                self.homing_stop_time = 0.0
                
            self.last_pos_for_homing = self.raw_pos
    def update_loop(self):
        # 1. Rutina de Homing obligatoria al inicio
        if not self.homing_done:
            self.process_homing()
            return 

        # 2. Cálculos de posición con offset (Tu fórmula original de CAN)
        current_pos_adjusted = ((self.raw_pos - self.pos_offset) * 27.5) / 1000.0

        # 3. Construimos el mensaje con el nombre estructural original
        state_msg = JointState()
        state_msg.header.stamp = self.get_clock().now().to_msg() 
        state_msg.name = ["state"] # Mantenemos el nombre idéntico a tu código CAN exitoso
        state_msg.position = [current_pos_adjusted]
        state_msg.velocity = [self.vel]
        state_msg.effort = [self.effort]
        
        # 4. Publicamos condicionado por la GUI tal y como lo tenías antes
        if self.interface == 'ON':
            self.sensor_msg_pub.publish(state_msg)

            if abs(self.torque_value) < 0.05:
                applied_torque = self.torque_value
            else:
                applied_torque = 0.05 if self.torque_value > 0 else -0.05
            self.publish_effort_command(applied_torque)
        else:
            # Si está OFF, mantenemos el torque en 0 para que puedas moverlo libremente
            self.publish_effort_command(0.0)

def main(args=None):
    rclpy.init(args=args)
    node = EduInterfaceControl()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish_effort_command(0.0)
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()