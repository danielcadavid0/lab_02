import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from tf_transformations import euler_from_quaternion
import math

# ¡NUEVO! - Import para graficar
import matplotlib.pyplot as plt
# ¡NUEVO!

# Definimos constantes para los estados
STATE_GO_FORWARD = 0
STATE_TURN = 1
STATE_GOAL_REACHED = 2

class BumpAndGoNode(Node):
    """
    Nodo para implementar el controlador Bump & Go.
    El robot avanza hasta que detecta un obstáculo cerca y entonces gira
    hacia el lado con más espacio.
    Se detiene cuando alcanza la posición del objetivo.
    Genera un gráfico de la trayectoria al finalizar.
    """
    def __init__(self):
        super().__init__('bump_and_go_node')
        # ¡MODIFICADO! - Log de inicio limpio
        self.get_logger().info('Movimiento iniciado. Buscando objetivo...')

        # 1. Declarar parámetros 
        self.declare_parameter('max_linear_vel', 0.2)  # m/s
        self.declare_parameter('max_angular_vel', 0.5) # rad/s
        self.declare_parameter('control_frequency', 10.0) # Hz
        self.declare_parameter('wall_threshold', 0.5) # metros
        
        self.declare_parameter('goal_x', 6.5) # Coordenada X del cubo
        self.declare_parameter('goal_y', 3.0) # Coordenada Y del cubo
        self.declare_parameter('goal_radius', 1.0) # Radio de tolerancia (en metros)

        # Obtener los valores de los parámetros
        self.linear_vel_ = self.get_parameter('max_linear_vel').get_parameter_value().double_value
        self.angular_vel_ = abs(self.get_parameter('max_angular_vel').get_parameter_value().double_value)
        self.frequency_ = self.get_parameter('control_frequency').get_parameter_value().double_value
        self.threshold_ = self.get_parameter('wall_threshold').get_parameter_value().double_value

        self.goal_x_ = self.get_parameter('goal_x').get_parameter_value().double_value
        self.goal_y_ = self.get_parameter('goal_y').get_parameter_value().double_value
        self.goal_radius_ = self.get_parameter('goal_radius').get_parameter_value().double_value

        # 2. Definir el Perfil de Calidad (QoS) para el LiDAR
        qos_profile_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # 3. Crear el Publicador para los comandos de velocidad 
        self.cmd_vel_pub_ = self.create_publisher(Twist, '/cmd_vel', 10)

        # 4. Crear el Suscriptor para el LiDAR 
        self.scan_sub_ = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback, # Función a ejecutar cuando llega un mensaje
            qos_profile_sensor # Usar el QoS de sensor
        )
        
        # 5. Suscriptor de Odometría
        self.odom_sub_ = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )
        
        # 6. Crear el Timer para el bucle de control 
        self.timer_ = self.create_timer(1.0 / self.frequency_, self.timer_callback)

        # 7. Variables de estado
        self.current_state_ = STATE_GO_FORWARD # Empezamos avanzando
        self.wall_distance_front_ = 10.0
        self.wall_distance_left_ = 10.0 
        self.wall_distance_right_ = 10.0
        
        self.current_x_ = 0.0 # Posición X actual
        self.current_y_ = 0.0 # Posición Y actual
        self.current_yaw_ = 0.0 # Orientación Yaw actual

        # ¡NUEVO! - Listas para guardar la trayectoria
        self.path_x_ = []
        self.path_y_ = []
        # ¡NUEVO!

    def scan_callback(self, msg):
        """
        Callback del suscriptor de /scan.
        Lee el cono frontal, y los sensores laterales izquierdo y derecho.
        """
        # El LiDAR del TB3 tiene 360 puntos.
        if len(msg.ranges) != 360:
            return # Aún no hay datos válidos
        
        # --- 1. Lógica del Cono Frontal ---
        arc_size = 10
        arc_right = msg.ranges[0:arc_size] 
        arc_left = msg.ranges[-arc_size:] 
        frontal_arc = arc_right + arc_left

        min_distance = 10.0 
        for distance in frontal_arc:
            if not math.isinf(distance) and not math.isnan(distance):
                if distance < min_distance:
                    min_distance = distance
        self.wall_distance_front_ = min_distance
        
        # --- 2. Lógica de Sensores Laterales ---
        
        left_dist = msg.ranges[90]
        right_dist = msg.ranges[270]

        # Guardar distancia izquierda (con protección inf/nan)
        if math.isinf(left_dist) or math.isnan(left_dist):
            self.wall_distance_left_ = 10.0
        else:
            self.wall_distance_left_ = left_dist

        # Guardar distancia derecha (con protección inf/nan)
        if math.isinf(right_dist) or math.isnan(right_dist):
            self.wall_distance_right_ = 10.0
        else:
            self.wall_distance_right_ = right_dist
            
    def odom_callback(self, msg):
        """
        Callback del suscriptor de /odom.
        Lee la posición (x, y) y la orientación (quaternión) para convertirla a yaw.
        """
        # 1. Extraer la posición
        self.current_x_ = msg.pose.pose.position.x
        self.current_y_ = msg.pose.pose.position.y
        
        # ¡NUEVO! - Guardar la posición para el gráfico
        self.path_x_.append(self.current_x_)
        self.path_y_.append(self.current_y_)
        # ¡NUEVO!
        
        # 2. Extraer el quaternión de la orientación
        orientation_q = msg.pose.pose.orientation
        
        # 3. Crear una lista con los componentes del quaternión
        q_list = [orientation_q.x, 
                  orientation_q.y, 
                  orientation_q.z, 
                  orientation_q.w]
        
        # 4. Usar la función para convertir
        (roll, pitch, yaw) = euler_from_quaternion(q_list)
        
        # 5. Guardar el ángulo yaw en la variable de la clase
        self.current_yaw_ = yaw
        
        # Logs de pose eliminados
            
    def timer_callback(self):
        """
        Callback principal del bucle de control.
        Implementa la máquina de estados con giro inteligente y detección de objetivo.
        """
        
        # --- Logs de depuración eliminados ---
        
        # 1. Crear el mensaje de velocidad (inicialmente quieto)
        msg = Twist()
        msg.linear.x = 0.0
        msg.angular.z = 0.0

        # 2. Calcular distancia al objetivo
        dist_to_goal = math.sqrt((self.goal_x_ - self.current_x_)**2 + (self.goal_y_ - self.current_y_)**2)
        
        # Log de validación de distancia eliminado
        
        # Si estamos cerca, cambiar a estado GOAL_REACHED (a menos que ya estemos)
        if dist_to_goal < self.goal_radius_ and self.current_state_ != STATE_GOAL_REACHED:
            # Log de "OBJETIVO ALCANZADO" intermedio eliminado
            self.current_state_ = STATE_GOAL_REACHED

        # 3. Lógica de la máquina de estados
        
        # --- ESTADO: FIN ---
        # ¡¡¡ SOLUCIÓN AQUÍ !!! (Toda esta sección fue indentada 4 espacios)
        if self.current_state_ == STATE_GOAL_REACHED:
            # Acción: Detenerse
            msg.linear.x = 0.0
            msg.angular.z = 0.0

            # ¡MODIFICADO! - Log de fin limpio
            self.get_logger().info('¡Movimiento terminado! Objetivo alcanzado.')

            # Publicar el mensaje de parada una última vez
            self.cmd_vel_pub_.publish(msg)

            # ¡¡¡ MODIFICACIÓN CLAVE !!!
            # No destruimos el nodo aquí.
            # En su lugar, levantamos una excepción para detener rclpy.spin()
            # y que el bloque 'finally' en main() se encargue de todo.
            raise rclpy.exceptions.ROSInterruptException
            
        # --- ESTADO: AVANZAR ---
        elif self.current_state_ == STATE_GO_FORWARD:
            # Acción: Avanzar
            msg.linear.x = self.linear_vel_
            
            # Transición: Si estamos cerca de la pared -> cambiar a estado GIRAR
            if self.wall_distance_front_ < self.threshold_:
                # Log de "Pared detectada" eliminado
                self.current_state_ = STATE_TURN
                msg.linear.x = 0.0 # Detenerse antes de girar

        # --- ESTADO: GIRAR ---
        elif self.current_state_ == STATE_TURN:
            
            # Lógica de giro inteligente
            if self.wall_distance_left_ > self.wall_distance_right_:
                # Hay más espacio a la izquierda, girar a la izquierda (angular.z positivo)
                msg.angular.z = self.angular_vel_ 
            else:
                # Hay más espacio a la derecha (o es igual), girar a la derecha (angular.z negativo)
                msg.angular.z = -self.angular_vel_
            
            # Transición: Si el camino está despejado -> cambiar a estado AVANZAR
            # Usamos un umbral un poco mayor para evitar oscilaciones
            if self.wall_distance_front_ > (self.threshold_ * 2):
                # Log de "Camino despejado" eliminado
                self.current_state_ = STATE_GO_FORWARD
                msg.angular.z = 0.0 # Detener el giro
        
        # 4. Publicar el mensaje de velocidad
        self.cmd_vel_pub_.publish(msg)

    # ¡NUEVO! - Función para generar el gráfico
    def generate_plot(self):
        """
        Genera y guarda un gráfico de la trayectoria del robot.
        """
        if not self.path_x_ or not self.path_y_:
            self.get_logger().info('No hay datos de trayectoria para graficar.')
            return
            
        try:
            plt.figure()
            # Dibuja la trayectoria
            plt.plot(self.path_x_, self.path_y_, label='Trayectoria')
            
            # Dibuja el punto de inicio
            plt.plot(self.path_x_[0], self.path_y_[0], 'go', label='Inicio') # 'go' = green circle
            
            # Dibuja el punto objetivo
            plt.plot(self.goal_x_, self.goal_y_, 'ro', label=f'Objetivo ({self.goal_x_}, {self.goal_y_})') # 'ro' = red circle
            
            # Dibuja el radio del objetivo
            goal_circle = plt.Circle((self.goal_x_, self.goal_y_), self.goal_radius_, color='r', fill=False, linestyle='--', label='Radio del objetivo')
            plt.gca().add_patch(goal_circle)
            
            plt.xlabel('X (m)')
            plt.ylabel('Y (m)')
            plt.title('Trayectoria del Robot (Bump & Go)')
            plt.legend()
            plt.grid(True)
            plt.axis('equal') # Asegura que los ejes X e Y tengan la misma escala
            
            # Guardar el gráfico en un archivo
            plot_filename = 'trayectoria_robot.png'
            plt.savefig(plot_filename)
            self.get_logger().info(f'Gráfico de trayectoria guardado en: {plot_filename}')
        
        except Exception as e:
            self.get_logger().error(f'No se pudo generar el gráfico: {e}')
            self.get_logger().warn('Asegúrate de tener "matplotlib" instalado: pip install matplotlib')
    # ¡NUEVO!

def main(args=None):
    rclpy.init(args=args)
    
    node = BumpAndGoNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Nodo detenido por el usuario.')
    except rclpy.exceptions.ROSInterruptException:
        node.get_logger().info('Nodo detenido por apagado (ej: objetivo alcanzado).')
    finally:
        # Detener el robot antes de salir (doble seguridad)
        stop_msg = Twist()
        if rclpy.ok(): # Comprobar si el nodo no ha sido destruido
            node.cmd_vel_pub_.publish(stop_msg)
            
            # ¡NUEVO! Generar el gráfico antes de destruir el nodo
            node.get_logger().info('Generando gráfico de trayectoria...')
            node.generate_plot()
            # ¡NUEVO!
            
            node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
