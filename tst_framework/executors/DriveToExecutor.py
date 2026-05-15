import threading
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
import rclpy.executors
import math

import TstML
import TstML.Executor

from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit


# Ugly hack to get a new name for each node
ros_name_counter = 0


def gen_name(name):
    global ros_name_counter
    ros_name_counter += 1
    return name + str(ros_name_counter)


class DriveToExecutor(TstML.Executor.AbstractNodeExecutor):
    def __init__(self, node, context):
        super().__init__(node, context)

        self.ros_node = Node(gen_name("driveto_node"))
        self.publisher_ = self.ros_node.create_publisher(SpeedLimit, "/speed_limit", 10)
        self._action_client = ActionClient(
            self.ros_node, NavigateToPose, "navigate_to_pose"
        )
        self.executor = rclpy.executors.MultiThreadedExecutor()
        self.executor.add_node(self.ros_node)
        self.thread = threading.Thread(target=self.executor.spin)
        self.thread.start()

        self.last_distance = None
        self.stuck_counter = 0

    def finalise(self):
        self.executor.shutdown()

    def start(self):
        x = 0.0
        y = 0.0
        yaw = 0.0
        speed_msg = SpeedLimit()
        speed_msg.percentage = False  # meters/second

        if self.node().hasParameter(TstML.TSTNode.ParameterType.Specific, "p"):
            p = self.node().getParameter(TstML.TSTNode.ParameterType.Specific, "p")
            x = p["x"]
            y = p["y"]
            print("Set some values ", p)

        if self.node().hasParameter(TstML.TSTNode.ParameterType.Specific, "heading"):
            yaw = self.node().getParameter(
                TstML.TSTNode.ParameterType.Specific, "heading"
            )

            self.ros_node.get_logger().info(
                f"Target set to: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}"
            )

        if self.node().hasParameter(
            TstML.TSTNode.ParameterType.Specific, "maximum-speed"
        ):
            speed = self.node().getParameter(
                TstML.TSTNode.ParameterType.Specific, "maximum-speed"
            )
            speed_msg.speed_limit = float(speed)
            # self.speed_timer = self.ros_node.create_timer(1.0, lambda: self._publish_speed(speed))
        else:
            speed_msg.speed_limit = 0.5

        time.sleep(0.5)
        self.publisher_.publish(speed_msg)
        self.ros_node.get_logger().info(
            f"Published speed limit: {speed_msg.speed_limit} m/s"
        )

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.orientation.z = math.sin(yaw / 2)
        goal_msg.pose.pose.orientation.w = math.cos(yaw / 2)

        self.ros_node.get_logger().info(
            f"Navigation goal created: ({x}, {y}) with direction facing {yaw}"
        )
        self.ros_node.get_logger().info("Waiting for navigation server...")

        self._action_client.wait_for_server()
        print("Navigation server ready!")

        self._send_goal_future = self._action_client.send_goal_async(
            goal_msg, self.feedback_callback
        )
        self.ros_node.get_logger().info("Goal sent to navigation server")

        self._send_goal_future.add_done_callback(self.goal_response_callback)
        print("send goal_callback")

        return TstML.Executor.ExecutionStatus.Started()


    def feedback_callback(self, feedback_msg):
        if hasattr(feedback_msg.feedback, "distance_remaining"):
            print(
                f"Distance remaining: {feedback_msg.feedback.distance_remaining:.2f}m",
                end="\r",
            )

    def goal_response_callback(self, future):
        self._goal_handle = future.result()
        if not self._goal_handle.accepted:
            self.executionFinished(TstML.Executor.ExecutionStatus.Aborted())
            self.ros_node.get_logger().error("Goal rejected :(")
        else:
            self.ros_node.get_logger().info("Goal accepted :)")

            self._get_result_future = self._goal_handle.get_result_async()
            self._get_result_future.add_done_callback(self.handle_result_callback)

    def handle_result_callback(self, future):
        result = future.result()
        self.ros_node.get_logger().info(
            f"Navigation FINISHED - Result: {result.status}"
        )
        self.executionFinished(TstML.Executor.ExecutionStatus.Finished())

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
        self.ros_node.get_logger().error("ABORT requested - Emergency stop!")
        self._goal_handle.cancel_goal_async()
        return TstML.Executor.ExecutionStatus.Aborted()
