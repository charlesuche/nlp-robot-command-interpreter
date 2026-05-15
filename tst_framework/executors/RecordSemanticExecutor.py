import json
import sys
import threading
import traceback
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import rclpy
from rclpy.node import Node
import rclpy.executors
from rclpy.callback_groups import ReentrantCallbackGroup
from ros_kdb_interfaces.srv import QueryDatabase, InsertTriples
from ros_kdb_interfaces.msg import Query
from air_simple_sim_msgs.msg import SemanticObservation
import TstML
import TstML.Executor
from tf2_ros import TransformException
import tf2_geometry_msgs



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

class RecordSemanticExecutor(TstML.Executor.AbstractNodeExecutor):
    def __init__(self, node, context):
        super().__init__(node, context)

        self.graphname = "semanticobject"
        self.topic = "semantic_sensor"

        self.ros_node = Node(gen_name("record_semantic_node"))

        self.executor = rclpy.executors.MultiThreadedExecutor()

        self.cb_group = ReentrantCallbackGroup()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.ros_node)

        self.query_node = Node(gen_name('query_node'))
        self.request_node = Node(gen_name('insert_node'))


        self.query_client = self.query_node.create_client(
            QueryDatabase, 
            '/kdb_server/sparql_query',
            callback_group=self.cb_group)
        
        self.request_client= self.request_node.create_client(
            InsertTriples, 
            '/kdb_server/insert_triples',
            callback_group=self.cb_group)

        self.executor.add_node(self.ros_node)
        self.executor.add_node(self.query_node)
        self.executor.add_node(self.request_node)

        self.thread = threading.Thread(target=self.executor.spin)
        self.thread.start()



    def finalise(self):
        self.executor.shutdown()

    def start(self):
        self.ros_node.get_logger().info('=== Recording Semantic ===')


        if self.node().hasParameter(TstML.TSTNode.ParameterType.Specific, "topic"):
            self.topic = self.node().getParameter(TstML.TSTNode.ParameterType.Specific, "topic") # creating thr subscriber
            self.ros_node.get_logger().info(f'Topic: {self.topic}')

        if self.node().hasParameter(TstML.TSTNode.ParameterType.Specific, "graphname"):
            self.topic = self.node().getParameter(TstML.TSTNode.ParameterType.Specific, "graphname") # for the query
            self.ros_node.get_logger().info(f'Graphname is {self.graphname}')

        self.subcription = self.ros_node.create_subscription(
            SemanticObservation, 'semantic_sensor', 
            self.semantic_callback, 10)

        return TstML.Executor.ExecutionStatus.Started()
    

    @display_exceptions
    def semantic_callback(self, msg):
        self.ros_node.get_logger().info('=== Recording Semantic Callback ===')
        self.ros_node.get_logger().info(f'UUID: {msg.uuid}, Class: {msg.klass}')

        uuid = msg.uuid            # found in the feedback msg
        klass = msg.klass

        # transform point to map frame
        try:

            point_transformed = self.tf_buffer.transform(
                msg.point, "map", 
                timeout=rclpy.duration.Duration(seconds=1.0))
                                                     
            x = point_transformed.point.x
            y = point_transformed.point.y

            self.ros_node.get_logger().info(f'Transformed to map: ({x:.2f}, {y:.2f})')

        except TransformException as ex:
            self.ros_node.get_logger().error(ex)

        sql_msg = f"""
            PREFIX gis: <http://www.ida.liu.se/~TDDE05/gis>
            PREFIX properties: <http://www.ida.liu.se/~TDDE05/properties>

            SELECT ?x ?y WHERE {{ 
            <{uuid}> a <{klass}> ;
            properties:location [ gis:x ?x; gis:y ?y ].
            }}
            """
        query = Query()
        
        query.graphnames = [self.graphname]
        query.format = 'json'
        query.query = sql_msg
        # query.bindings = ''
        # query.service = ''

        request = QueryDatabase.Request()
        request.queries = [query]

        self.future = self.query_client.call_async(request)
        self.executor.spin_until_future_complete(self.future)

        result = self.future.result()

        # Debug: Check what we got
        self.ros_node.get_logger().info(f'Query result type: {type(result)}')
        self.ros_node.get_logger().info(f'Query results length: {len(result.results)}')
    
        if len(result.results) == 0 or not result.results[0]:
            self.ros_node.get_logger().warn('Query returned empty result - object not in DB')
            data = {"results": {"bindings": []}}
        else:
            # try:
            raw_result = result.results[0]
            self.ros_node.get_logger().info(f'Raw result: "{raw_result}"')
            data = json.loads(raw_result)


        # chaeck if object already exists
        if len(data["results"]["bindings"]) > 0:
            self.ros_node.get_logger().info(f'Object {uuid} already in database')
            for row in data["results"]["bindings"]:
                self.ros_node.get_logger().info(f' Existing, {klass} at {row["x"]["value"]}, {row["y"]["value"]}')

        else:
            self.ros_node.get_logger().info(f' Inserting new observation, {klass} at ({x:.2f}, {y:.2f})')

            insert_request = InsertTriples.Request()
            insert_request.graphname = self.graphname
            insert_request.format = "ttl"
            insert_request.content = f"""@prefix gis: <http://www.ida.liu.se/~TDDE05/gis> .
            @prefix properties: <http://www.ida.liu.se/~TDDE05/properties> .
            <{uuid}> a <{klass}> ;
                    properties:location [ gis:x {x}; gis:y {y} ] ."""

            self.future = self.request_client.call_async(insert_request)
            self.executor.spin_until_future_complete(self.future)

            self.ros_node.get_logger().info(f"Sucessfully Inserted {uuid} ({klass}) into database")

    def pause(self):
        self.ros_node.get_logger().info('Pause is not possible.')
        return TstML.Executor.ExecutionStatus.Running()
    def resume(self):
        return TstML.Executor.ExecutionStatus.Running()
    def stop(self):
        # self._goal_handle.cancel_goal()
        return TstML.Executor.ExecutionStatus.Finished()
    def abort(self):
        self._goal_handle.cancel_goal()
        return TstML.Executor.ExecutionStatus.Aborted()