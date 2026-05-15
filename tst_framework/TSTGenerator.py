import json
import sys
import threading
import traceback
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.node import Node
import rclpy.executors
from rclpy.callback_groups import ReentrantCallbackGroup
from ros_kdb_interfaces.srv import QueryDatabase
from ros_kdb_interfaces.msg import Query
import TstML
import TstML.Executor
from rclpy.action import ActionClient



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

class TSTGenerator(TstML.Executor.AbstractNodeExecutor):
    def __init__(self, node, context):
        super(TstML.Executor.AbstractNodeExecutor, self).__init__(node, context)

        self.graphname = "semanticobject"

        self.query_node = Node(gen_name('query_node'))
        
        self.ros_node = Node(gen_name("human_node"))

        self.executor = rclpy.executors.MultiThreadedExecutor()
        self.cb_group = ReentrantCallbackGroup()

        self._action_client = ActionClient(
            self.ros_node, 
            NavigateToPose, 
            'navigate_to_pose')
        
        self.query_client = self.query_node.create_client(
            QueryDatabase, 
            '/kdb_server/sparql_query',
            callback_group=self.cb_group)

        self.executor.add_node(self.ros_node)
        self.executor.add_node(self.query_node)

        self.thread = threading.Thread(target=self.executor.spin)
        self.thread.start()


    def finalise(self):
        self.executor.shutdown()

    def start(self):
        self.ros_node.get_logger().info('=== TST Generator starting ===')

        sql_msg = """PREFIX gis: <http://www.ida.liu.se/~TDDE05/gis> 
                     PREFIX properties: <http://www.ida.liu.se/~TDDE05/properties> 
                     SELECT ?obj_id ?class ?x ?y
                     WHERE { ?obj_id a ?class ; 
                            properties:location [ gis:x ?x; gis:y ?y ] .}"""

        query = Query()
        query.graphnames = [self.graphname]
        query.format = 'json'
        query.query = sql_msg

        request = QueryDatabase.Request()
        request.queries = [query]

        future = self.query_client .call_async(request)
        self.executor.spin_until_future_complete(future)

        result = future.result()

        if not result.results[0]:
            self.ros_node.get_logger().error('No result found in DB')
            self.executionFinished(TstML.Executor.ExecutionStatus.Aborted())
            return TstML.Executor.ExecutionStatus.Aborted()

    
        data = json.loads(result.results[0])
        unvisited_humans = []

        for row in data['results']['bindings']:
            obj_class = row['class']['value']
            x_ = float(row['x']['value'])
            y_ = float(row['y']['value'])

            if obj_class == 'human':
                unvisited_humans.append((x_, y_))

            data_ = {
                "children": [],
                "common_params": {},
                "name": "seq",
                "params": {}}
            

            for x, y in unvisited_humans:
                
                child = {"children": [],
                         "common_params": {},
                         "name": "drive-to",
                         "params": {
                             "p": {
                                 "rostype": "Point",
                                 "x": x,
                                 "y": y,
                                 "z": 0}}}
                
                data_['children'].append(child)

            
            with open("air_lab3/drive-to-humans.json", "w") as outfile:
                json.dump(data_, outfile, indent=2)

            self.ros_node.get_logger().info(f'TST written with {len(unvisited_humans)} humans')
            self.executionFinished(TstML.Executor.ExecutionStatus.Finished())
            return TstML.Executor.ExecutionStatus.Started()
        
    def feedback_callback(self, feedback_msg):
            pass
    def goal_response_callback(self, future):
        self._goal_handle = future.result()
        if not self._goal_handle.accepted:
            self.executionFinished(TstML.Executor.ExecutionStatus.Aborted())
            self.ros_node.get_logger().error('Goal rejected :(')
        else:
            self.ros_node.get_logger().info('Goal accepted :)')

            self._get_result_future = self._goal_handle.get_result_async()
            self._get_result_future.add_done_callback(self.handle_result_callback)

    def handle_result_callback(self, future):
        result = future.result()
        self.ros_node.get_logger().info(f'Navigation FINISHED - Result: {result.status}')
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
    


