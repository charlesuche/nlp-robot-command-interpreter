#!/usr/bin/env python3
import json
import rclpy
from rclpy.node import Node
from ros_kdb_interfaces.srv import QueryDatabase
from ros_kdb_interfaces.msg import Query

class TSTGenerator(Node):
    def __init__(self):
        super().__init__('tst_generator')
        
        self.query_client = self.create_client(QueryDatabase, '/kdb_server/sparql_query')
        self.query_client.wait_for_service()
        
        self.get_logger().info('=== TST Generator Started ===')
    
    def query_humans(self):

        query_str = """PREFIX gis: <http://www.ida.liu.se/~TDDE05/gis>
PREFIX properties: <http://www.ida.liu.se/~TDDE05/properties>

SELECT ?obj_id ?x ?y WHERE { ?obj_id a <human> ;
properties:location [ gis:x ?x; gis:y ?y ] . }"""
        
        query = Query()
        query.graphnames = ['semanticobject']
        query.format = 'json'
        query.query = query_str
        
        request = QueryDatabase.Request()
        request.queries = [query]
        
        future = self.query_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        
        result = future.result()
        
        if not result.results or not result.results[0]:
            self.get_logger().warn('Empty result from query')
            return []
            
        data = json.loads(result.results[0])
        
        humans = []
        for row in data['results']['bindings']:
            human = {
                'id': row['obj_id']['value'],
                'x': float(row['x']['value']),
                'y': float(row['y']['value'])
            }
            humans.append(human)
            self.get_logger().info(f'Found human at ({human["x"]:.2f}, {human["y"]:.2f})')
        
        return humans
    
    def generate_tst(self, humans, output_file='drive_to_humans.json'):
        children = []
        
        for i, human in enumerate(humans):
            drive_node = {
                "children": [],
                "common_params": {},
                "name": "drive-to",  
                "params": {          
                    "p": {
                        "rostype": "Point",
                        "x": human['x'],
                        "y": human['y'],
                        "z": 0.0
                    }
                }
            }
            children.append(drive_node)
        
        tst = {
            "children": children,
            "common_params": {},
            "name": "seq",
            "params": {}
        }
        
        with open(output_file, 'w') as f:
            json.dump(tst, f, indent=4)
        
        self.get_logger().info(f'TST generated: {output_file}')
        self.get_logger().info(f'Total waypoints: {len(humans)}')
        
        return output_file

def main():
    rclpy.init()
    node = TSTGenerator()
    
    # Query for humans
    humans = node.query_humans()
    
    if not humans:
        node.get_logger().warn('No humans found in database!')
        print('\n No humans found in database!')
        print('Make sure you ran the exploration first.')
    else:
        # Generate TST
        tst_file = node.generate_tst(humans)
        print(f'\ TST file created: {tst_file}')
        print(f'Total humans to visit: {len(humans)}')
        print(' Execute with:')
        print(f'ros2 service call /execute_tst air_lab_interfaces/srv/ExecuteTst "tst_file: \\"{tst_file}\\""')
    
    rclpy.shutdown()

if __name__ == '__main__':
    main()
