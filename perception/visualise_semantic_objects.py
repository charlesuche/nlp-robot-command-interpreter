

import rclpy
import rclpy.node
import visualization_msgs.msg
import geometry_msgs.msg
import std_msgs.msg
import json

from ros_kdb_interfaces.msg import Query
from ros_kdb_interfaces.srv import QueryDatabase 
from rclpy.callback_groups import ReentrantCallbackGroup



# # Ugly hack to get a new name for each node
# ros_name_counter = 0
# def gen_name(name):
#     global ros_name_counter
#     ros_name_counter += 1
#     return name + str(ros_name_counter)

def create_point(x, y, z):
    msg = geometry_msgs.msg.Point()
    msg.x = x
    msg.y = y
    msg.z = z
    return msg

def create_color(r, g, b, a):
    msg = std_msgs.msg.ColorRGBA()
    msg.r = r
    msg.g = g
    msg.b = b
    msg.a = a
    return msg

class VisualiseSemanticObjects(rclpy.node.Node):

    def __init__(self):
        super().__init__('visualise_semantic_objects')

        cb_group = ReentrantCallbackGroup()

        # create publisher
        self.display_marker_pub = self.create_publisher(
            visualization_msgs.msg.MarkerArray,
            'semantic_sensor_visualisation',
            10
        )

        # create query client
        self.query_client = self.create_client(QueryDatabase, '/kdb_server/sparql_query', callback_group=cb_group)

        self.get_logger().info('Waiting for database service...')
        self.query_client.wait_for_service()
        self.get_logger().info('Database service ready!')

        self.timer = self.create_timer(0.5, self.timer_callback)
        

    def timer_callback(self):


        sql_msg = """PREFIX gis: <http://www.ida.liu.se/~TDDE05/gis> 
                     PREFIX properties: <http://www.ida.liu.se/~TDDE05/properties> 
                     SELECT ?obj_id ?class ?x ?y
                     WHERE { ?obj_id a ?class ; 
                            properties:location [ gis:x ?x; gis:y ?y ] .}"""
        
        query = Query() 
        query.graphnames = ['semanticobject']
        query.format = 'json'
        query.query = sql_msg

        request = QueryDatabase.Request()
        request.queries = [query]

        future = self.query_client.call_async(request)
        future.add_done_callback(self.handle_sparql_result)

        #executor.spin_until_future_complete(future)
        # query_node = rclpy.node.Node(gen_name('query_node'))
        # query_client = query_node.create_client(QueryDatabase, '/kdb_server/sparql_query')
        # executor = rclpy.executors.MultiThreadedExecutor()

        #executor.add_node(query_node)
        #thread = threading.Thread(target=executor.spin)
        #thread.start()


    def handle_sparql_result(self, future):
        try:
            result = future.result()
            data = json.loads(result.results[0])

            marker = visualization_msgs.msg.Marker()
            marker.id     = 1242 # identifier the marker, should be unique
            marker.header.frame_id = "odom"
            marker.type   = visualization_msgs.msg.Marker.CUBE_LIST
            marker.action = 0
            marker.scale.x = 0.5
            marker.scale.y = 0.5
            marker.scale.z = 0.5
            marker.pose.orientation.w = 1.0
            marker.color.a = 1.0

            human_count = 0
            table_count = 0

            if 'results' in data and 'bindings' in data['results']:

                for row in data['results']['bindings']:
                    obj_class = row['class']['value']
                    x = float(row['x']['value'])
                    y = float(row['y']['value'])

                    if obj_class == 'human': # RED
                        marker.points.append(create_point(x, y, 0.0))
                        marker.colors.append(create_color(1.0, 0.0, 0.0, 1.0))
                        human_count += 1
                        self.get_logger().info(f'Human detected at ({x:2f}, {y:2f})')

                    elif obj_class == 'table': # GREEN
                        marker.points.append(create_point(y, y, 0.0))
                        marker.colors.append(create_color(0.0, 1.0, 0.0, 1.0))
                        table_count += 1
                        self.get_logger().info(f'Table detected at ({x:2f}, {y:2f})')

                self.get_logger().info(f'Visualising: {human_count} humans, {table_count} table')
            else:
                self.get_logger().info('No objects found in database')

            marker_array = visualization_msgs.msg.MarkerArray()
            marker_array.markers = [marker]
            self.display_marker_pub.publish(marker_array)

        except Exception as e:
            self.get_logger().error(f'Error processing query results: {e}')


        
    """marker.points.append(create_point(2.0, 3.0, 0.0))
    marker.points.append(create_point(5.0, 2.0, 0.0))

    marker.colors.append(create_color(1.0, 0.5, 0.5, 1.0))
    marker.colors.append(create_color(0.5, 1.0, 0.5, 1.0))

    marker_array = visualization_msgs.msg.MarkerArray()
    marker_array.markers = [marker]

    display_marker_pub.publish(marker_array) """

def main():
    #global display_marker_pub
    rclpy.init()
    node = VisualiseSemanticObjects()

    # display_marker_pub = node.create_publisher(visualization_msgs.msg.MarkerArray, 'semantic_sensor_visualisation', 10)
    # timer = node.create_timer(0.5, timer_callback)

    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
