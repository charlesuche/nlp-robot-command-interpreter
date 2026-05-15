import rclpy
import math
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class VelocityPublisher(Node):

    def __init__(self):

        super().__init__('lab2_node')
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)

        self.timer = self.create_timer(0.5, self.timer_callback)

        self.subscription = self.create_subscription(
            Odometry, '/odom', 
            self.odom_callback, 10)
        
        self.last_x = None
        self.last_y = None
        self.total_distance = 0.0
        self.stopped = False

        self.declare_parameters(
            namespace='',
            parameters=[
                ('linear', 0.5),
                ('angular', 0.1),
                ('distance', 1.0)
            ]
        )

        self.linear = self.get_parameter('linear').value
        self.angular = self.get_parameter('angular').value
        self.max_distance = self.get_parameter('distance').value

    def timer_callback(self):
        if self.stopped:
            return
        msg = Twist()
        msg.linear.x = self.linear
        msg.angular.z = self.angular
        self.publisher_.publish(msg)
        self.get_logger().info(
            'Publishing cmd_vel: linear velocity: "%f" angular velocity: "%f"' % (msg.linear.x, msg.angular.z))

    def odom_callback(self, msg):
        if self.stopped:
            return
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # Record starting position on first message
        if self.last_x is None:
            self.last_x = x
            self.last_y = y
            return

        distance = math.sqrt((x - self.last_x)**2 + (y - self.last_y)**2)
        self.total_distance += distance
        self.last_x = x
        self.last_y = y
        # self.get_logger().info('Distance travelled: "%f"' % distance)
        self.get_logger().info('Total Distance travelled: "%f"' % self.total_distance)

        if self.total_distance >= self.max_distance:
            self.get_logger().info('Reached 1.0 meters, stopping!')
            self.stopped = True
            stop_msg = Twist()  
            self.publisher_.publish(stop_msg)



def main(args=None):
    rclpy.init(args=args)
    node = VelocityPublisher()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()