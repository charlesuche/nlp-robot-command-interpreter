import sys
import threading
import traceback
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
import rclpy.executors
import TstML
import TstML.Executor

from irobot_create_msgs.action import Undock



def display_exceptions(func):
    def wrapper(*args):
        try:
            return func(*args)
        except Exception as ex:
            traceback.print_exception(*sys.exc_info())
            print(f"Unhandled exception was caught: '{ex}")
    return wrapper

# Ugly hack to get a new name for each ROS node
ros_name_counter = 0
def gen_name(name):
    global ros_name_counter
    ros_name_counter += 1
    return name + str(ros_name_counter)

        
class UndockExecutor(TstML.Executor.AbstractNodeExecutor):
    def __init__(self, node, context):
        # base constructor 
        super(TstML.Executor.AbstractNodeExecutor, self).__init__(node, context)

        # create new Ros node for this executor
        self.ros_node = Node(gen_name("undock_node"))
        
        # undock action
        self._action_client = ActionClient(self.ros_node, Undock, 'undock')

        # Ros executor to proces callbacks
        self.executor = rclpy.executors.MultiThreadedExecutor()
        self.executor.add_node(self.ros_node)

        # spins ROS in bg thread
        self.thread = threading.Thread(target=self.executor.spin)
        self.thread.start()
    
    # cleans up ROS executor when done
    def finalise(self):
        self.executor.shutdown() 
        
    def start(self):
        self.ros_node.get_logger().info('=== Starting Undock ===')
        goal_msg = Undock.Goal()

        self.ros_node.get_logger().info('Waiting for undock server...')
        self._action_client.wait_for_server()
        self.ros_node.get_logger().info('Server ready, sending goal')

        self._send_goal_future = self._action_client.send_goal_async(goal_msg, self.feedback_callback)
        self._send_goal_future.add_done_callback(self.goal_response_callback)
        return TstML.Executor.ExecutionStatus.Started()
        
    def feedback_callback(self, feedback_msg):
        self.ros_node.get_logger().info(f'Progress: {feedback_msg.feedback}')

    @display_exceptions
    def goal_response_callback(self, future):
        self._goal_handle = future.result()

        if not self._goal_handle.accepted:
            self.executionFinished(TstML.Executor.ExecutionStatus.Aborted())
            self.ros_node.get_logger().error('Goal rejeted :(')
        else:
            self.ros_node.get_logger().info('Goal accepted :)')

            self._get_result_future = self._goal_handle.get_result_async()
            self._get_result_future.add_done_callback(self.handle_result_callback)

    @display_exceptions
    def handle_result_callback(self, future):
        print("Undocking Successful!")
        self.executionFinished(TstML.Executor.ExecutionStatus.Finished())


    def pause(self):
        self.ros_node.get_logger().info('Pause is not possible.')
        return TstML.Executor.ExecutionStatus.Running()
    def resume(self):
        return TstML.Executor.ExecutionStatus.Running()
    def stop(self):
        self._goal_handle.cancel_goal()
        return TstML.Executor.ExecutionStatus.Finished()
    def abort(self):
        self._goal_handle.cancel_goal()
        return TstML.Executor.ExecutionStatus.Aborted()





