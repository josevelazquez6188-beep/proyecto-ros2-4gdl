import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from std_msgs.msg import String
from visualization_msgs.msg import Marker
from builtin_interfaces.msg import Duration


class TaskFSMNode(Node):
    def __init__(self):
        super().__init__('task_fsm_node')

        self.state = 'HOME'
        self.retry_count = 0
        self.max_retries = 3
        self.objects_processed = 0
        self.start_time = time.time()

        self.L1 = 0.25
        self.L2 = 0.30
        self.L3 = 0.24
        self.table_z = 0.75

        self.bins = {
            'rojo':  (0.15,  0.35, 0.85),
            'verde': (0.00,  0.38, 0.85),
            'azul':  (-0.15, 0.35, 0.85),
        }

        self.current_target = None
        self.last_detection = None
        self.moving = False

        self.traj_client = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.sub_vision = self.create_subscription(
            String, '/vision/detected_object', self.vision_cb, 10)
        self.pub_marker = self.create_publisher(Marker, '/fsm/status_marker', 10)

        self.timer = self.create_timer(0.5, self.fsm_step)
        self.get_logger().info('Nodo FSM iniciado en estado HOME.')

    def vision_cb(self, msg):
        parts = msg.data.split('|')
        if len(parts) >= 4:
            self.last_detection = (
                parts[0], float(parts[1]), float(parts[2]), float(parts[3])
            )

    def solve_ik_4dof(self, x, y, z):
        q1 = math.atan2(y, x)
        r = math.hypot(x, y)
        z_rel = (z - self.table_z) - self.L1 + 0.06

        d = math.hypot(r, z_rel)
        if d > (self.L2 + self.L3) * 0.98:
            return None

        cos_q3 = (d**2 - self.L2**2 - self.L3**2) / (2 * self.L2 * self.L3)
        cos_q3 = max(-1.0, min(1.0, cos_q3))
        q3 = math.acos(cos_q3)

        alpha = math.atan2(-z_rel, r)
        beta = math.atan2(self.L3 * math.sin(q3), self.L2 + self.L3 * math.cos(q3))
        q2 = alpha - beta

        q4 = (math.pi / 2.0) - (q2 + q3)
        return [q1, q2, q3, q4]

    def send_joints(self, q_list, duration_sec=2.0):
        if not self.traj_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn('Servidor de trayectoria no disponible.')
            return False

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['joint_1', 'joint_2', 'joint_3', 'joint_4']

        point = JointTrajectoryPoint()
        point.positions = [float(q) for q in q_list]
        point.time_from_start = Duration(sec=int(duration_sec), nanosec=0)
        goal.trajectory.points.append(point)

        self.moving = True
        future = self.traj_client.send_goal_async(goal)
        future.add_done_callback(self.goal_response_cb)
        return True

    def goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.moving = False
            self.state = 'RECUPERACION'
            return
        res_future = goal_handle.get_result_async()
        res_future.add_done_callback(self.result_cb)

    def result_cb(self, future):
        self.moving = False

    def publish_rviz_marker(self):
        marker = Marker()
        marker.header.frame_id = 'world'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.position.x = 0.0
        marker.pose.position.y = 0.0
        marker.pose.position.z = 1.35
        marker.scale.z = 0.08
        marker.color.a = 1.0
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.text = f"ESTADO FSM: {self.state} | Completados: {self.objects_processed}"
        self.pub_marker.publish(marker)

    def fsm_step(self):
        self.publish_rviz_marker()
        if self.moving:
            return

        if self.state == 'HOME':
            if self.send_joints([1.57, -0.5, 0.8, 1.2], 2.0):
                self.last_detection = None
                self.state = 'DETECTAR'

        elif self.state == 'DETECTAR':
            if self.last_detection is not None:
                self.current_target = self.last_detection
                self.retry_count = 0
                self.get_logger().info(f'Objeto detectado: {self.current_target}')
                self.state = 'APROXIMAR'
            else:
                self.retry_count += 1
                if self.retry_count > self.max_retries:
                    self.get_logger().info('Zona vacía o sin detecciones. Pasando a FIN.')
                    self.state = 'FIN'

        elif self.state == 'APROXIMAR':
            _, x, y, z = self.current_target
            q = self.solve_ik_4dof(x, y, z + 0.12)
            if q and self.send_joints(q, 2.0):
                self.state = 'TOMAR'
            else:
                self.state = 'RECUPERACION'

        elif self.state == 'TOMAR':
            _, x, y, z = self.current_target
            q = self.solve_ik_4dof(x, y, z)
            if q and self.send_joints(q, 2.0):
                self.get_logger().info('Objeto tomado.')
                self.state = 'TRANSPORTAR'
            else:
                self.state = 'RECUPERACION'

        elif self.state == 'TRANSPORTAR':
            color = self.current_target[0]
            bx, by, bz = self.bins.get(color, (0.0, 0.35, 0.85))
            q = self.solve_ik_4dof(bx, by, bz + 0.10)
            if q and self.send_joints(q, 2.0):
                self.state = 'SOLTAR'
            else:
                self.state = 'RECUPERACION'

        elif self.state == 'SOLTAR':
            color = self.current_target[0]
            bx, by, bz = self.bins.get(color, (0.0, 0.35, 0.85))
            q = self.solve_ik_4dof(bx, by, bz)
            if q and self.send_joints(q, 1.0):
                self.objects_processed += 1
                self.state = 'VERIFICAR'
            else:
                self.state = 'RECUPERACION'

        elif self.state == 'VERIFICAR':
            self.get_logger().info(f'Ciclo completado. Total objetos: {self.objects_processed}')
            self.state = 'HOME'

        elif self.state == 'RECUPERACION':
            self.get_logger().warn('Falla detectada. Ejecutando RECUPERACIÓN a HOME.')
            self.retry_count += 1
            if self.retry_count > self.max_retries:
                self.state = 'FIN'
            else:
                self.state = 'HOME'

        elif self.state == 'FIN':
            elapsed = time.time() - self.start_time
            self.get_logger().info(
                f'=== TAREA FINALIZADA === Objetos: {self.objects_processed} | Tiempo total: {elapsed:.2f}s'
            )
            self.timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = TaskFSMNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
