import math
from dataclasses import dataclass
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

@dataclass
class Goal:
    x: float
    y: float

def yaw_from_quat(q):
    # z,w suffices for planar yaw
    import math
    return 2.0*math.atan2(q.z, q.w)

class Bug1(Node):
    def __init__(self):
        super().__init__('bug1')
        self.declare_parameter('goal_x', 2.0)
        self.declare_parameter('goal_y', 1.0)
        self.goal = Goal(self.get_parameter('goal_x').get_parameter_value().double_value,
                         self.get_parameter('goal_y').get_parameter_value().double_value)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/nav_state', 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)

        self.pose = None
        self.min_range = float('inf')
        self.phase = 'GOAL_SEEK'
        self.boundary_start = None
        self.closest = (float('inf'), None)  # (dist_to_goal, pose_at_min)

        self.timer = self.create_timer(0.05, self.step)
        self.get_logger().info(f'Bug1 ativo. Goal=({self.goal.x:.2f},{self.goal.y:.2f})')

    def odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, yaw_from_quat(msg.pose.pose.orientation))

    def scan_cb(self, msg: LaserScan):
        # pega o mínimo à frente (±20°)
        n = len(msg.ranges)
        span = max(1, int(20.0 * math.pi/180.0 / msg.angle_increment))
        mid = n//2
        vals = [r for r in msg.ranges[max(0, mid-span):min(n, mid+span)] if msg.range_min < r < msg.range_max]
        self.min_range = min(vals) if vals else float('inf')

    def dist_goal(self):
        if not self.pose:
            return float('inf')
        x,y,_ = self.pose
        return math.hypot(self.goal.x-x, self.goal.y-y)

    def heading_to_goal(self):
        x,y,th = self.pose
        return math.atan2(self.goal.y-y, self.goal.x-x) - th

    def publish_state(self, txt):
        self.state_pub.publish(String(data=txt))

    def step(self):
        if not self.pose:
            return
        dgoal = self.dist_goal()
        if dgoal < 0.15:
            self.publish_state('REACHED')
            self.cmd_pub.publish(Twist())
            return

        cmd = Twist()

        if self.phase == 'GOAL_SEEK':
            self.publish_state('GOAL_SEEK')
            if self.min_range < 0.30:
                self.phase = 'BOUNDARY_FOLLOW'
                self.boundary_start = self.pose
                self.closest = (dgoal, self.pose)
            else:
                # siga para o goal
                ang = self.wrap(self.heading_to_goal())
                cmd.angular.z = max(-1.0, min(1.0, 2.0*ang))
                cmd.linear.x = 0.18*(1.0 - min(abs(ang)/1.0, 1.0))
        else:
            self.publish_state('BOUNDARY_FOLLOW')
            # simples wall-follow à direita
            desired = 0.35
            err = desired - self.min_range if self.min_range < float('inf') else 0.0
            cmd.linear.x = 0.12
            cmd.angular.z = -1.0*err

            # guarda pose mais próxima do goal
            if dgoal < self.closest[0]:
                self.closest = (dgoal, self.pose)

            # condição de saída: linha para o goal está livre
            if self.min_range > 0.45:
                ang = self.wrap(self.heading_to_goal())
                if abs(ang) < 0.35:
                    self.phase = 'GOAL_SEEK'

        self.cmd_pub.publish(cmd)

    @staticmethod
    def wrap(a):
        while a > math.pi:
            a -= 2*math.pi
        while a < -math.pi:
            a += 2*math.pi
        return a

def main():
    rclpy.init()
    n = Bug1()
    rclpy.spin(n)
    n.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
