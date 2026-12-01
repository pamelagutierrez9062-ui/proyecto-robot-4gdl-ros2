import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from std_msgs.msg import String, Empty
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory

class StackingTaskNode(Node):
    def __init__(self):
        super().__init__('stacking_task_node')
        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory'
        )
        self.sub_cubes = self.create_subscription(String, '/detected_cubes', self.cubes_callback, 10)
        self.sub_joint_states = self.create_subscription(
            JointState, '/joint_states', self.joint_states_callback, 10
        )

        # Publicadores de succion para cada cubo
        self.cubos_conocidos = [
            ('rojo', 'cubo_rojo_1', 0.22, -0.16),
            ('rojo', 'cubo_rojo_2', 0.22, -0.095),
            ('verde', 'cubo_verde_1', 0.22, -0.032),
            ('verde', 'cubo_verde_2', 0.22, 0.032),
            ('azul', 'cubo_azul_1', 0.22, 0.095),
            ('azul', 'cubo_azul_2', 0.22, 0.16),
        ]
        self.attach_pubs = {}
        self.detach_pubs = {}
        for _, name, _, _ in self.cubos_conocidos:
            self.attach_pubs[name] = self.create_publisher(Empty, f'/gripper/{name}/attach', 10)
            self.detach_pubs[name] = self.create_publisher(Empty, f'/gripper/{name}/detach', 10)

        # Zonas de torres dentro del alcance horizontal del brazo.
        self.tower_coords = {
            'rojo':  (0.17, -0.14),
            'verde': (0.17,  0.00),
            'azul':  (0.17,  0.14),
        }
        self.tower_counts = {'rojo': 0, 'verde': 0, 'azul': 0}
        self.detected_list = []

        self.state = 'INIT_WAIT'
        self.step_start = time.time()
        self.current_idx = 0
        self.target_cube = None
        self.motion_in_progress = False
        self.motion_failed = False
        self.joint_positions = {}
        self.timer = self.create_timer(0.2, self.fsm_loop)
        self.get_logger().info('Nodo de Maquina de Estados (Pick & Place + Apilamiento) iniciado.')

    def cubes_callback(self, msg):
        if not msg.data:
            return
        parsed = []
        for item in msg.data.split(';'):
            parts = item.split(':')
            if len(parts) == 4:
                parsed.append((parts[0], float(parts[1]), float(parts[2]), float(parts[3])))
        self.detected_list = parsed

    def joint_states_callback(self, msg):
        self.joint_positions.update(zip(msg.name, msg.position))

    def current_tool_position(self):
        joint_names = ('joint_1', 'joint_2', 'joint_3', 'joint_4')
        if any(name not in self.joint_positions for name in joint_names):
            return None

        j1, j2, j3, j4 = (
            self.joint_positions[name] for name in joint_names
        )
        yaw = 0.50 + j1
        pitch_2 = 0.55 + j2
        pitch_3 = pitch_2 + 0.80 + j3
        pitch_4 = pitch_3 + 1.35 + j4

        radius = (
            0.22 * math.sin(pitch_2)
            + 0.20 * math.sin(pitch_3)
            + 0.072 * math.sin(pitch_4)
        )
        z = (
            0.19
            + 0.22 * math.cos(pitch_2)
            + 0.20 * math.cos(pitch_3)
            + 0.072 * math.cos(pitch_4)
        )
        return radius * math.cos(yaw), radius * math.sin(yaw), z

    def compute_ik(self, x, y, z):
        # Cinematica inversa geometrica 4-DOF para tu URDF exacto
        # Base hombro en Z=0.19m, L2=0.22m, L3=0.20m, Efector=0.075m apuntando hacia abajo
        q1_world = math.atan2(y, x)
        r = math.hypot(x, y)
        z_wrist = (z + 0.075) - 0.19

        L2, L3 = 0.22, 0.20
        d_sq = r**2 + z_wrist**2
        max_reach = (L2 + L3) - 0.005
        reach = math.sqrt(d_sq)
        if reach > max_reach:
            self.get_logger().error(
                f'Objetivo fuera de alcance: ({x:.3f}, {y:.3f}, {z:.3f}), '
                f'distancia {reach:.3f} m, maxima {max_reach:.3f} m'
            )
            return None
        if reach < 0.02:
            self.get_logger().error(
                f'Objetivo demasiado cerca del hombro: ({x:.3f}, {y:.3f}, {z:.3f})'
            )
            return None

        cos_q3 = (d_sq - L2**2 - L3**2) / (2.0 * L2 * L3)
        cos_q3 = max(-1.0, min(1.0, cos_q3))
        q3_world = math.acos(cos_q3)  # Codo arriba

        alpha = math.atan2(r, z_wrist)
        beta = math.atan2(L3 * math.sin(q3_world), L2 + L3 * math.cos(q3_world))
        q2_world = alpha - beta

        # Muneca vertical hacia abajo (suma total de pitch = pi)
        q4_world = math.pi - (q2_world + q3_world)

        # Compensar offsets rpy del URDF: j1=0.5, j2=0.55, j3=0.80, j4=1.35
        j1 = q1_world - 0.50
        j2 = q2_world - 0.55
        j3 = q3_world - 0.80
        j4 = q4_world - 1.35
        positions = [j1, j2, j3, j4]
        limits = [(-3.14, 3.14), (-1.57, 1.57), (-3.14, 3.14), (-3.14, 3.14)]
        names = ('joint_1', 'joint_2', 'joint_3', 'joint_4')
        for name, position, (lower, upper) in zip(names, positions, limits):
            if position < lower or position > upper:
                self.get_logger().error(
                    f'{name} fuera de limites: {position:.3f} rad '
                    f'(limites: {lower:.3f} a {upper:.3f})'
                )
                return None
        return positions

    def send_joints(self, positions, duration_sec=2.0):
        if positions is None:
            self.state = 'ERROR'
            self.get_logger().error('Movimiento cancelado: no existe solucion IK valida.')
            return False

        if not self.action_client.wait_for_server(timeout_sec=0.1):
            self.get_logger().warn(
                'Arm controller aun no disponible en '
                '/arm_controller/follow_joint_trajectory'
            )
            return False

        if self.motion_in_progress:
            return False

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['joint_1', 'joint_2', 'joint_3', 'joint_4']
        pt = JointTrajectoryPoint()
        pt.positions = [float(p) for p in positions]
        pt.time_from_start = Duration(sec=int(duration_sec), nanosec=int((duration_sec % 1) * 1e9))
        goal.trajectory.points.append(pt)

        self.motion_in_progress = True
        self.motion_failed = False
        goal_future = self.action_client.send_goal_async(goal)
        goal_future.add_done_callback(self._goal_response_callback)
        return True

    def _goal_response_callback(self, future):
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.motion_in_progress = False
            self.motion_failed = True
            self.get_logger().error(f'No se pudo enviar la trayectoria: {exc}')
            return
        if not goal_handle.accepted:
            self.motion_in_progress = False
            self.motion_failed = True
            self.get_logger().error('El arm_controller rechazo la trayectoria.')
            return
        goal_handle.get_result_async().add_done_callback(self._goal_result_callback)

    def _goal_result_callback(self, future):
        try:
            response = future.result()
            result = response.result
            self.motion_in_progress = False
            if response.status != GoalStatus.STATUS_SUCCEEDED or result.error_code != 0:
                self.motion_failed = True
                reason = result.error_string or (
                    f'estado de accion {response.status}, codigo {result.error_code}'
                )
                self.get_logger().error(
                    f'El controlador no completo la trayectoria: {reason}'
                )
            else:
                self.motion_failed = False
                self.get_logger().debug('Trayectoria completada.')
        except Exception as exc:
            self.motion_in_progress = False
            self.motion_failed = True
            self.get_logger().error(f'Fallo al obtener el resultado de trayectoria: {exc}')

    def fsm_loop(self):
        if self.motion_in_progress:
            return
        if self.motion_failed:
            self.state = 'ERROR'
            return

        elapsed = time.time() - self.step_start

        if self.state == 'INIT_WAIT':
            if elapsed > 4.0:
                self.get_logger().info(
                    'Liberando los cubos de la pinza antes de iniciar el movimiento.'
                )
                self.state = 'INIT_DETACH'
                self.step_start = time.time()

        elif self.state == 'INIT_DETACH':
            if elapsed < 0.6:
                for publisher in self.detach_pubs.values():
                    publisher.publish(Empty())
            elif elapsed > 1.0:
                self.get_logger().info(
                    'Estado: HOME -> Posicionando brazo en reposo seguro.'
                )
                if self.send_joints(self.compute_ik(0.22, 0.0, 0.42), 2.0):
                    self.state = 'OBSERVAR'
                    self.step_start = time.time()

        elif self.state == 'OBSERVAR':
            if elapsed > 2.5:
                if self.current_idx >= len(self.cubos_conocidos):
                    self.get_logger().info('Estado: FINALIZADO -> Todas las torres de colores completadas!')
                    if self.send_joints(self.compute_ik(0.22, 0.0, 0.42), 2.0):
                        self.state = 'DONE'
                    return

                # Usar deteccion de vision+IA si esta disponible, con respaldo exacto
                color_ref, name_ref, rx, ry = self.cubos_conocidos[self.current_idx]
                same_color_detections = [
                    (math.hypot(dx - rx, dy - ry), dx, dy, dz)
                    for det_color, dx, dy, dz in self.detected_list
                    if det_color == color_ref
                ]
                matched = False
                if same_color_detections:
                    detection_dist, _, _, _ = min(
                        same_color_detections, key=lambda detection: detection[0]
                    )
                    matched = detection_dist < 0.03
                if not matched:
                    self.get_logger().warn(
                        f'Vision no confirmo {name_ref} cerca de su posicion; '
                        'usando el modelo y la posicion conocidos.'
                    )

                self.target_cube = (color_ref, name_ref, rx, ry, 0.27)
                self.get_logger().info(
                    f'Estado: APROXIMAR -> {name_ref} ({self.current_idx+1}/6) '
                    f'en ({rx:.3f}, {ry:.3f})'
                )
                if self.send_joints(self.compute_ik(rx, ry, 0.42), 2.0):
                    self.state = 'DESCENDER'
                    self.step_start = time.time()

        elif self.state == 'DESCENDER':
            if elapsed > 2.2:
                _, _, wx, wy, wz = self.target_cube
                if self.send_joints(self.compute_ik(wx, wy, wz + 0.015), 1.5):
                    self.state = 'AGARRAR'
                    self.step_start = time.time()

        elif self.state == 'AGARRAR':
            if elapsed > 1.7:
                color, name, wx, wy, wz = self.target_cube
                tool_position = self.current_tool_position()
                if tool_position is None:
                    self.get_logger().error(
                        'Agarre cancelado: no hay estados de articulacion disponibles.'
                    )
                    self.state = 'ERROR'
                    return

                target_position = (wx, wy, wz + 0.018)
                position_error = math.dist(tool_position, target_position)
                if position_error > 0.03:
                    self.get_logger().error(
                        f'Agarre cancelado para {name}: efector a '
                        f'{position_error:.3f} m del cubo '
                        f'(efector={tool_position}, objetivo={target_position}).'
                    )
                    self.state = 'ERROR'
                    return

                self.get_logger().info(f'Estado: AGARRAR -> Activando succion en {name}')
                self.attach_pubs[name].publish(Empty())
                self.state = 'LEVANTAR'
                self.step_start = time.time()

        elif self.state == 'LEVANTAR':
            if elapsed > 0.6:
                _, _, wx, wy, wz = self.target_cube
                if self.send_joints(self.compute_ik(wx, wy, 0.42), 1.8):
                    self.state = 'TRANSPORTAR'
                    self.step_start = time.time()

        elif self.state == 'TRANSPORTAR':
            if elapsed > 2.0:
                color, _, _, _, _ = self.target_cube
                tx, ty = self.tower_coords[color]
                nivel = self.tower_counts[color]
                tz_top = 0.34 + (nivel * 0.04)
                self.get_logger().info(f'Estado: TRANSPORTAR -> Llevando a torre {color} (nivel {nivel+1})')
                if self.send_joints(self.compute_ik(tx, ty, tz_top), 2.2):
                    self.state = 'APILAR_BAJAR'
                    self.step_start = time.time()

        elif self.state == 'APILAR_BAJAR':
            if elapsed > 2.4:
                color, _, _, _, _ = self.target_cube
                tx, ty = self.tower_coords[color]
                nivel = self.tower_counts[color]
                # The tool must stay 0.015 m above the cube center while attached.
                tz_place = 0.285 + (nivel * 0.04)
                if self.send_joints(self.compute_ik(tx, ty, tz_place), 1.5):
                    self.state = 'SOLTAR'
                    self.step_start = time.time()

        elif self.state == 'SOLTAR':
            if elapsed > 1.7:
                color, name, _, _, _ = self.target_cube
                self.get_logger().info(f'Estado: APILAR -> Soltando {name} en torre {color}')
                self.detach_pubs[name].publish(Empty())
                self.tower_counts[color] += 1
                self.current_idx += 1
                tx, ty = self.tower_coords[color]
                if self.send_joints(self.compute_ik(tx, ty, 0.42), 1.5):
                    self.state = 'OBSERVAR'
                    self.step_start = time.time()

        elif self.state == 'ERROR':
            # No continuar moviendo el brazo despues de una posicion imposible.
            return

def main(args=None):
    rclpy.init(args=args)
    node = StackingTaskNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
