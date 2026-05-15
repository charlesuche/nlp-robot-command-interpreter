#!/usr/bin/env python3
import json
import math
import os
import threading
import rclpy
import rclpy.executors
from rclpy.node import Node
from ros_kdb_interfaces.msg import Query
from ros_kdb_interfaces.srv import QueryDatabase
from nav_msgs.msg import Odometry
from air_lab_interfaces.srv import ExecuteTst
from air_lab_interfaces.msg import Goal, Goals


# Ugly hack to get a new name for each node
ros_name_counter = 0


def gen_name(name):
    global ros_name_counter
    ros_name_counter += 1
    return name + str(ros_name_counter)


file_counter = 0


class Decision(Node):
    def __init__(self):
        super().__init__("decision_generator")

        self.subscription = self.create_subscription(
            Goals, "goals_requests", self.listener_callback, 10
        )

        self.odom_sub = self.create_subscription(
            Odometry, "/odom", self.odom_callback, 2
        )

        # store robot current position
        self.curr_bot_x = 0
        self.curr_bot_y = 0
        self.last_target = None

        self.executor_ = rclpy.executors.MultiThreadedExecutor()

        self.query_node = Node(gen_name("query_node"))
        self.query_client = self.query_node.create_client(
            QueryDatabase, "/kdb_server/sparql_query"
        )
        self.query_client.wait_for_service()
        self.executor_.add_node(self.query_node)
        self.executor_.add_node(self)

        self.drive_node = Node(gen_name("tst_node"))
        self.drive_client = self.drive_node.create_client(ExecuteTst, "/execute_tst")
        self.executor_.add_node(self.drive_node)

        self.executor_.add_node(self)
        self.thread = threading.Thread(target=self.executor_.spin)
        self.thread.start()
        os.makedirs("goals", exist_ok=True)
        self.get_logger().info("=== Decision Generator Started ===")

    def odom_callback(self, msg):
        self.curr_bot_x = msg.pose.pose.position.x
        self.curr_bot_y = msg.pose.pose.position.y

    def listener_callback(self, msg):
        global file_counter

        self.get_logger().info('I heard: "%s"' % msg)

        for command in msg.goals:
            self.find_qoute = ""
            self.command = command

            if self.command.type == "goto":
                self.find_qoute = self.command.destination
            elif self.command.type == "bring":
                self.find_qoute = self.command.object
            elif self.command.type == "explore":
                pass

            self.get_logger().info(
                f"Command: {self.command.type}, target: {self.find_qoute}"
            )

            sql_msg = """PREFIX gis: <http://www.ida.liu.se/~TDDE05/gis>
            PREFIX properties: <http://www.ida.liu.se/~TDDE05/properties>
            SELECT ?obj_id ?class ?x ?y ?tags 
            WHERE { ?obj_id a ?class ;
            properties:location [ gis:x ?x; gis:y ?y ] ;
            properties:tags ?tags . }"""

            query = Query()
            query.graphnames = ["semanticobject"]
            query.format = "json"
            query.query = sql_msg

            request = QueryDatabase.Request()
            request.queries = [query]

            future = self.query_client.call_async(request)
            # rclpy.spin_until_future_complete(self, future)
            self.executor_.spin_until_future_complete(future)

            result = future.result()

            if not result.results or not result.results[0]:
                self.get_logger().warn("Empty result from request")
                return []

            data = json.loads(result.results[0])

            x = None
            y = None
            x_dest = None
            y_dest = None
            shortest_dist = float("inf")
            target_x, target_y = (
                self.last_target
                if self.last_target
                else (self.curr_bot_x, self.curr_bot_y)
            )
            self.get_logger().info(
                f"Target reference point: ({target_x:.2f}, {target_y:.2f})"
            )
            self.get_logger().info(
                f"curr_bot: ({self.curr_bot_x:.2f}, {self.curr_bot_y:.2f})"
            )
            self.get_logger().info(f"last_target: {self.last_target}")

            for row in data["results"]["bindings"]:
                if self.command.type == "goto":
                    if (
                        row["tags"]["value"].lower() == self.find_qoute.lower()
                        and row["class"]["value"] == "office"
                    ):
                        x = float(row["x"]["value"])
                        y = float(row["y"]["value"])
                        self.last_target = (x, y)
                        self.get_logger().info(f"Found office at ({x:.2f}, {y:.2f})")
                        # break

                elif self.command.type == "bring":
                    if row["class"]["value"] == "vendingmachine":
                        tags = row["tags"]["value"].lower()

                        if self.find_qoute.lower() in tags:
                            vx = float(row["x"]["value"])
                            vy = float(row["y"]["value"])

                            self.get_logger().info(f"Checking VM ({vx:.2f}, {vy:.2f})")

                            dist = math.sqrt(
                                (vx - target_x) ** 2 + (vy - target_y) ** 2
                            )
                            self.get_logger().info(
                                f"VM at ({vx:.2f}, {vy:.2f}) dist={dist:.2f} from target ({target_x:.2f}, {target_y:.2f})"
                            )
                            if dist < shortest_dist:
                                shortest_dist = dist
                                x, y = vx, vy


            if command.type == "bring":
                if command.destination != "User":
                    for row in data["results"]["bindings"]:
                        if (
                            row.get("tags", {}).get("value", "").lower()
                            == command.destination.lower()
                            and row["class"]["value"] == "office"
                        ):
                            x_dest = float(row["x"]["value"])
                            y_dest = float(row["y"]["value"])
                            self.get_logger().info(
                                f"Delivering to {command.destination} at ({x_dest:.2f}, {y_dest:.2f})"
                            )
                            break
                    if x_dest is None:
                        self.get_logger().warn(
                            f"Could not find office for {command.destination}, using current pos"
                        )
                        x_dest = self.curr_bot_x
                        y_dest = self.curr_bot_y
                else:
                    if self.last_target:
                        x_dest, y_dest = self.last_target
                    else:
                        x_dest = self.curr_bot_x
                        y_dest = self.curr_bot_y

            if self.command.type == "goto" and x is not None and y is not None:
                data_ = {
                    "children": [],
                    "common_params": {},
                    "name": "seq",
                    "params": {},
                }

                child = {
                    "children": [],
                    "common_params": {},
                    "name": "drive-to",
                    "params": {"p": {"rostype": "Point", "x": x, "y": y, "z": 0}},
                }

                data_["children"].append(child)
                path = os.path.join(os.getcwd(), f"goals/drive-to-{file_counter}.json")

                with open(path, "w") as outfile:
                    json.dump(data_, outfile, indent=2)
                file_counter += 1

                tst_request = ExecuteTst.Request()
                tst_request.tst_file = path
                future = self.drive_client.call_async(tst_request)
                print("future assigned")
                self.executor_.spin_until_future_complete(future)
                print("spin finish")

            elif self.command.type == "bring" and x is not None and y is not None:
                # if self.last_target:
                #     return_x, return_y = self.last_target
                if x_dest is None or y_dest is None:
                    self.get_logger().error("Destination/Office not found")
                    return
                # else:
                #     return_x = self.curr_bot_x
                #     return_y = self.curr_bot_y
                data_ = {
                    "children": [],
                    "common_params": {},
                    "name": "seq",
                    "params": {},
                }

                child_coffee = {
                    "children": [],
                    "common_params": {},
                    "name": "drive-to",
                    "params": {"p": {"rostype": "Point", "x": x, "y": y, "z": 0}},
                }
                child_dest = {
                    "children": [],
                    "common_params": {},
                    "name": "drive-to",
                    "params": {
                        "p": {"rostype": "Point", "x": x_dest, "y": y_dest, "z": 0}
                    },
                }

                data_["children"].append(child_coffee)
                data_["children"].append(child_dest)
                path = os.path.join(os.getcwd(), f"goals/drive-to-{file_counter}.json")

                with open(path, "w") as outfile:
                    json.dump(data_, outfile, indent=2)
                file_counter += 1

                tst_request = ExecuteTst.Request()
                tst_request.tst_file = path
                future = self.drive_client.call_async(tst_request)
                print("future assigned")
                self.executor_.spin_until_future_complete(future)
                print("spin finish")

            elif self.command.type == "explore":
                data_ = {
                    "children": [],
                    "common_params": {},
                    "name": "seq",
                    "params": {},
                }

                child = {
                    # "children": [],
                    # "common_params": {},
                    "name": "explore",
                    "params": {
                        "radius": 5.0,
                        "count": 5,
                        # "a": 0,
                        # "b": 1,
                    },
                }

                data_["children"].append(child)
                path = os.path.join(os.getcwd(), f"goals/drive-to-{file_counter}.json")

                with open(path, "w") as outfile:
                    json.dump(data_, outfile, indent=2)
                file_counter += 1

                tst_request = ExecuteTst.Request()
                tst_request.tst_file = path
                future = self.drive_client.call_async(tst_request)
                print("future assigned")
                self.executor_.spin_until_future_complete(future)
                print("spin finish")

        return


def main():
    print("decision incoming")
    rclpy.init()
    decision_client = Decision()
    # decision_client.executor_.spin()
    rclpy.spin(decision_client)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
