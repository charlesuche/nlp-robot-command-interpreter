import random
import rclpy
import math
from rclpy.action import ActionClient
from rclpy.node import Node

from nav2_msgs.action import NavigateToPose


class RandomExploration(Node):

    def __init__(self):
        super().__init__('random_exploration')
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.last_distance_remaining = None
        self.stuck_counter = 0
        self.goal_active = False
        self.cancelling = False
 
    def send_goal(self, x, y, angle):
        if self.goal_active or self.cancelling:
            self.get_logger().warn("Goal already active. Not sending new one")
            return
        self.goal_active = True
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.orientation.w = math.cos(angle/2)
        goal_msg.pose.pose.orientation.z = math.sin(angle/2)

        self._action_client.wait_for_server()

        self._send_goal_future = self._action_client.send_goal_async(goal_msg, self.feedback_callback)

        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def random_goal(self):
        xmin , xmax = -5.0, 5.0
        ymin, ymax = -5.0, 5.0

        x = random.uniform(xmin, xmax)
        y = random.uniform(ymin, ymax)

        angle = random.uniform(-math.pi, math.pi)

        self.get_logger().info(f'new random goal: x={x: .2f}, y={y: .2f}, angle={angle: .2f}')

        return x, y, angle

    def goal_response_callback(self, future):
        self._goal_handle = future.result()
        if not self._goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            self.goal_active = False
            x, y, angle = self.random_goal()
            self.send_goal(x, y, angle)
            return

        self.get_logger().info('Goal accepted :)')
        self.goal_active = True

        self._get_result_future = self._goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):

        self.goal_active = False
        self.cancelling = False
        self.stuck_counter = 0
        self.last_distance_remaining = None

        result = future.result()
        status = result.status
        self.get_logger().info('Result msg: {0}'.format(future.result()))

        if status == 4:  # SUCCEEDED
            self.get_logger().info('Goal succeeded!')
        else:
            self.get_logger().warn('Goal did not succeed, picking new goal')

        x, y, angle = self.random_goal()
        self.send_goal(x, y, angle)
          
    def feedback_callback(self, feedback_msg):
        if self.cancelling:
            return
        distance_remaining = feedback_msg.feedback.distance_remaining
        self.get_logger().info(f'Distance remaining: {distance_remaining:.2f}')

        if self.last_distance_remaining is not None:
            delta = abs(self.last_distance_remaining - distance_remaining)
            if delta < 0.01:
                self.stuck_counter += 1
            else:
                self.stuck_counter = 0
        self.last_distance_remaining = distance_remaining

        if self.stuck_counter > 100:
            self.get_logger().warn('Robot appears stuck, cancelling goal...')
            self.stuck_counter = 0
            self.cancelling = True
            
            self._goal_handle.cancel_goal_async()

            #cancel_future.add_done_callback(self.cancel_done_callback)
        #print(feedback_msg.feedback)å
        #return

    def cancel_done_callback(self, future):
        self.get_logger().info('Goal cancelled, picking new goal from get_result_callback')
        # self.goal_active = False
        # self.cancelling = False
        # self.last_distance_remaining = None
        # self.stuck_counter = 0
        # self.cance
        # x, y, angle = self.random_goal()
        # self.send_goal(x, y, angle)
        # self.cancelling = False

def main(args=None):
    rclpy.init(args=args)

    action_client = RandomExploration()

    # action_client.send_goal(10.0, 5.0, 1.0)
    x, y, angle = action_client.random_goal()
    action_client.send_goal(x, y, angle)


    rclpy.spin(action_client)

if __name__ == '__main__':
    main()
