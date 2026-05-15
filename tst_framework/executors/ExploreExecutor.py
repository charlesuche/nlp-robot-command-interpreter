import time
import traceback
import math
import random
import threading
import rclpy
from rclpy.node import Node
import sys
import TstML
from rclpy.action import ActionClient
import rclpy.executors
from nav_msgs.msg import Odometry

from nav2_msgs.action import NavigateToPose


def display_exceptions(func):
    def wrapper(*args):
        try:
            return func(*args)
        except Exception as ex:
            traceback.print_exception(*sys.exc_info())
            print(f"Unhandled exception was caught: '{ex}")

    return wrapper


# Ugly hack to get a new name for each node
ros_name_counter = 0


def gen_name(name):
    global ros_name_counter
    ros_name_counter += 1
    return name + str(ros_name_counter)


class ExploreExecutor(TstML.Executor.AbstractNodeExecutor):
    def __init__(self, node, context):
        super().__init__(node, context)

        self.ros_node = Node(gen_name("explore_node"))

        self._action_client = ActionClient(
            self.ros_node, NavigateToPose, "navigate_to_pose"
        )
        self.executor = rclpy.executors.MultiThreadedExecutor()
        self.executor.add_node(self.ros_node)
        self.thread = threading.Thread(target=self.executor.spin)
        self.thread.start()

        self.active = False
        self.count = 5
        # self.radius = 5.0
        self.goal_sent = 0
        self.start_y = 0.0
        self.start_x = 0.0
        self.get_pos = False

        self.last_distance_remaining = 100.0
        self.stuck_start_time = time.time()
        self.is_stuck = False
   

    def finalise(self):
        self.executor.shutdown()

    def start(self):
        self.active = True
        if self.node().hasParameter(TstML.TSTNode.ParameterType.Specific, "count"):
            self.count = self.node().getParameter(
                TstML.TSTNode.ParameterType.Specific, "count"
            )
        if self.node().hasParameter(TstML.TSTNode.ParameterType.Specific, "radius"):
            self.radius = self.node().getParameter(
                TstML.TSTNode.ParameterType.Specific, "radius"
            )

        self.get_pos = False
        self.odom_sub = self.ros_node.create_subscription(
            Odometry, "/odom", self.odom_callback, 10
        )

        self.ros_node.get_logger().info("=== Starting Exploring ===")
        self._action_client.wait_for_server()
        self.ros_node.get_logger().info("Server ready, sending goal")

        self.random_goal()
        return TstML.Executor.ExecutionStatus.Started()

    def odom_callback(self, msg):
        if not self.get_pos:
            self.start_x = msg.pose.pose.position.x
            self.start_y = msg.pose.pose.position.y
            self.get_pos = True

            self.ros_node.get_logger().info(
                f"Start position locked: ({self.start_x}, {self.start_y})"
            )

            self.ros_node.destroy_subscription(self.odom_sub)

    def random_goal(self):
        if not self.active:
            return

        if not self.get_pos:
            self.ros_node.get_logger().info("Waiting for odom position...")
            threading.Timer(0.5, self.random_goal).start()
            return

        # find random point within the circular radius
        angle = random.uniform(-math.pi, math.pi)
        r = random.uniform(0, self.radius)
        x = self.start_x + r * math.cos(angle)
        y = self.start_y + r * math.sin(angle)

        self.ros_node.get_logger().info(f"New position: ({x}, {y})")

        dist = math.sqrt((x - self.start_x) ** 2 + (y - self.start_y) ** 2)

        # resets stuck logic for every new trip
        self.last_distance_remaining = 100.0
        self.stuck_start_time = time.time()
        self.is_stuck = False

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.orientation.w = math.cos(angle / 2)
        goal_msg.pose.pose.orientation.z = math.sin(angle / 2)

        self.ros_node.get_logger().info(
            f"Goal {self.goal_sent + 1}/{self.count}: ({x:.2f}, {y:2f}) | "
            f"Start: ({self.start_x:.2f}, {self.start_y:.2f}) | "
            f"Distance from start: {dist:.2f} | Radius: {self.radius}"
        )
        self._send_goal_future = self._action_client.send_goal_async(
            goal_msg, self.feedback_callback
        )
        self._send_goal_future.add_done_callback(self.goal_response_callback)

        return TstML.Executor.ExecutionStatus.Started()

    def feedback_callback(self, feedback_msg):

        curr_dist = feedback_msg.feedback.distance_remaining

        delta = abs(self.last_distance_remaining - curr_dist)
        if delta < 0.05:
            self.stuck_start_time = time.time()
            self.last_distance_remaining = curr_dist
        else:
            # if bot hasn't moved 5cm, check how long it's been stuck here
            time_elapsed = time.time() - self.stuck_start_time
            if time_elapsed > 50.0:
                self.ros_node.get_logger().warn(
                    f"Stuck! {time_elapsed:.1f}sec! Trying new goal..."
                )
                self.is_stuck = True
                if hasattr(self, "_goal_handle"):
                    self._goal_handle.cancel_goal_async()

    @display_exceptions
    def goal_response_callback(self, future):
        self._goal_handle = future.result()

        if not self._goal_handle.accepted:
            # self.executionFinished(TstML.Executor.ExecutionStatus.Aborted())
            self.ros_node.get_logger().warn("Goal rejected :(, trying new one")
            self.random_goal()
            return
        else:
            self.ros_node.get_logger().info("Goal accepted :)")
            self._get_result_future = self._goal_handle.get_result_async()
            self._get_result_future.add_done_callback(self.handle_result_callback)

    @display_exceptions
    def handle_result_callback(self, future):
        if not self.active:
            return

        self.goal_sent += 1
        if self.goal_sent >= self.count:
            self.ros_node.get_logger().info("Exploration complete")
            self.executionFinished(TstML.Executor.ExecutionStatus.Finished())
        else:
            time.sleep(1.5)
            self.random_goal()
        # result = future.result()
        # status = result.status
        # if status == 4:  # SUCCEEDED
        #     self.goal_sent += 1
        #     self.ros_node.get_logger().info(f'Goal reached! ({self.goal_sent}/{self.count})')
        # else:
        #     self.ros_node.get_logger().warn(f'Goal did not succeed (status={status}), not counting')

        # if self.goal_sent >= self.count:
        #     self.ros_node.get_logger().info(f'Goal Reached - Result: {result.status} sending new goal')
        #     self.executionFinished(TstML.Executor.ExecutionStatus.Finished())
        #     return
        # self.random_goal()

    def pause(self):
        self.ros_node.get_logger().info("Pause...")
        return TstML.Executor.ExecutionStatus.Running()

    def resume(self):
        return TstML.Executor.ExecutionStatus.Running()

    def stop(self):
        self.ros_node.get_logger().warn("STOP requested - Cancelling navigation goal")
        self._goal_handle.cancel_goal()
        return TstML.Executor.ExecutionStatus.Finished()

    def abort(self):
        self.active = False
        self.ros_node.get_logger().error("ABORT requested - Emergency stop!")
        self._goal_handle.cancel_goal_async()
        return TstML.Executor.ExecutionStatus.Aborted()
