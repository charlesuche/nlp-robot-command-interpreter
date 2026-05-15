
from std_srvs.srv import Empty
import TstML
import ament_index_python
import rclpy
from rclpy.node import Node
from air_lab_interfaces.srv import ExecuteTst
import TstML.Executor
from .undock_executor import UndockExecutor
from .dock_executor import DockExecutor
from .DriveToExecutor import DriveToExecutor
from .ExploreExecutor import ExploreExecutor

from .RecordSemanticExecutor import RecordSemanticExecutor
from .TSTGenerator import TSTGenerator

import traceback
import sys

def display_exception(func):
    def wrapper(*args):
        try:
            return func(*args)
        except Exception as ex:
            traceback.print_exception(*sys.exc_info())
            print(f"Unhandled exception was caught: '{ex}'")
    return wrapper


class TstExecutor(Node):

    def __init__(self):
        super().__init__('tst_executor')
        self.srv = self.create_service(
            ExecuteTst,
            'execute_tst',
            self.execute_tst_callback)
        
        self.group = rclpy.callback_groups.ReentrantCallbackGroup()
        self.abort_srv = self.create_service(Empty, 'abort', self.callback_abort, callback_group = self.group)
        self.stop_srv = self.create_service(Empty, 'stop', self.callback_stop, callback_group = self.group)
        self.pause_srv = self.create_service(Empty, 'pause', self.callback_pause, callback_group = self.group)
        self.resume_srv = self.create_service(Empty, 'resume', self.callback_resume, callback_group = self.group)

        self.get_logger().info("Ready to execute TST")
        
        # creates registry with node executor
        self.tst_registry = TstML.TSTNodeModelsRegistry()

        # Loads all known node definitions nefore using them
        self.tst_registry.loadDirectory(ament_index_python.get_package_prefix("air_tst") +  "/share/air_tst/configs")

        # Create a registry with node executors dictionary
        self.tst_executor_registry = TstML.Executor.NodeExecutorRegistry()

        # Setup the executors for sequence and concurrent

        self.tst_executor_registry.registerNodeExecutor(
        self.tst_registry.model("seq"),
        TstML.Executor.DefaultNodeExecutor.Sequence)

        self.tst_executor_registry.registerNodeExecutor(
        self.tst_registry.model("conc"),
        TstML.Executor.DefaultNodeExecutor.Concurrent)

        self.tst_executor_registry.registerNodeExecutor(
            self.tst_registry.model("undock"),
        UndockExecutor)

        self.tst_executor_registry.registerNodeExecutor(
            self.tst_registry.model("dock"),
            DockExecutor)
        
        self.tst_executor_registry.registerNodeExecutor(
            self.tst_registry.model("drive-to"),
            DriveToExecutor)
    
        self.tst_executor_registry.registerNodeExecutor(
            self.tst_registry.model("explore"),
            ExploreExecutor)
        
        self.tst_executor_registry.registerNodeExecutor(
            self.tst_registry.model("record-semantic"),
            RecordSemanticExecutor)
        

        
        self.tst_executor_registry.registerNodeExecutor(
            self.tst_registry.model("drive-to-human"),
            TSTGenerator)

    def execute_tst_callback(self, request, response):
        
        self.get_logger().info(f'Received file: {request.tst_file}')

        # Load a tree for execution / Load tst file
        tst_node = TstML.TSTNode.load(request.tst_file, self.tst_registry)

        # Create an executor using the executors defined
        # in tst_executor_registry. Creates a list of how to actually execute different nodes type
        self.tst_executor = TstML.Executor.Executor(tst_node,
            self.tst_executor_registry)

        # Start execution
        self.tst_executor.start()

        # Block until the execution has finished
        status = self.tst_executor.waitForFinished()

        # Display the result of execution
        if status.type() == TstML.Executor.ExecutionStatus.Type.Finished:
            print("Execution successful")
        elif status.type() == TstML.Executor.ExecutionStatus.Type.Failed:
            print("Execution failed: {}".format(status.message()))
        else:
            print("Execution failed!")
        return response
    @display_exception
    def callback_abort(self, request, response):
        print(self.tst_executor.abort())
        return response
    @display_exception
    def callback_stop(self, request, response):
        print(self.tst_executor.stop())
        return response
    @display_exception
    def callback_pause(self, request, response):
        print(self.tst_executor.pause())
        return response
    @display_exception
    def callback_resume(self, request, response):
        print(self.tst_executor.resume())
        return response
    



def main():
    rclpy.init()

    node = TstExecutor()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()

    rclpy.shutdown()


if __name__ == '__main__':
    main()