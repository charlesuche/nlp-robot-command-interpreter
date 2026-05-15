import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from air_lab_interfaces.msg import Goal, Goals

GOTO_SYM = ['go to', 'goto', 'navigate to', 'take me to', 'head to',
            'move to', 'drive to', 'visit', 'proceed to', 'make for']
BRING_SYM = ['bring', 'get me', 'fetch', 'grab', 'carry', 'import',
             'retrieve', 'pass', 'return', 'provide']
EXPLORE_SYM = ['explore', 'look around', 'wander', 'search', 'scout', 'roam']

PREPOSITION = [" to ", " for ", " into ", "toward"]

def parse_single_command(text):
    text = text.strip().lower().rstrip('!,.')
    goal = Goal()

    for syn in GOTO_SYM:
        if text.startswith(syn):
            destination = text[len(syn):].strip().title()
            if destination:
                goal.type = 'goto'
                goal.destination = destination
                goal.object = ''
                return goal
            

    for syn in BRING_SYM:
        if text.startswith(syn):
            obj = text[len(syn):].strip()
            for prep in PREPOSITION:
                if prep in obj:
                    obj_part, dest_part = obj.split(prep, 1)

                    goal.type = 'bring'
                    goal.object = obj_part.strip().title()
                    goal.destination = dest_part.strip().title()
                    return goal
            
            goal.type = 'bring'
            goal.object = obj.title()
            goal.destination = 'User'
            return goal
            
    for syn in EXPLORE_SYM:
        if syn in text:
            goal.type = 'explore'
            goal.object = ''
            goal.destination = ''
            return goal
    
    return None


def parse_text_command(text):

    splitters = [' and then ', ' and ', ' then ', '  also ', ', ']

    fragments = [text]
    for splitter in splitters:
        new_fragments = []
        for fragment in fragments:
            new_fragments.extend(fragment.split(splitter))
        fragments = new_fragments

    goals = []
    for fragment in fragments:
        fragment = fragment.strip()
        if not fragment:
            continue
        goal = parse_single_command(fragment)
        if goal:
            goals.append(goal)
        else:
            print(f'[text_to_goals] Unrecognized fragment: "{fragment}"')

    return goals



class MinimalService(Node):

    def __init__(self):
        super().__init__('minimal_subscriber')

        self.subscription = self.create_subscription(
            String, 
            'text_command', 
            self.listener_callback, 10)
        
        self.subscription
        self.publisher = self.create_publisher(Goals,
                                               'goals_requests', 10)
        self.get_logger().info('Ready fo command')

    def listener_callback(self, msg):
        
        self.get_logger().info('I heard: "%s"' % msg.data)
        self.words = msg.data.strip()

        # self.goal_type = self.words[0].lower().rstrip('!')
        # self.goal_object = ""
        # self.goal_destination = ""

        goals = parse_text_command(self.words)
        
        if not goals:
            self.get_logger().warn(f'No goals parsed from: "{self.words}"')
            return
        
        # if self.goal_type == "goto":
        #     self.goal_destination = self.words[1]
        # elif self.goal_type == "bring":
        #     self.goal_object = self.words[1]
        #     self.goal_destination = "User"
        # elif self.goal_type == "explore":
        #     pass


        msg = Goals()
        msg.goals = goals
        self.publisher.publish(msg)


        #msg.object = self.goal_object
        #msg.destination = self.goal_destination

        # self.request = Goals()
        # self.request.goals.append(msg)
        # self.publisher.publish(self.request)

        for g in goals:
            self.get_logger().info(
                f' Goal -> type={g.type} object={g.object} destination={g.destination}'
            )



def main(args=None):
    print('Hi from air_lab6.')
    rclpy.init(args=args)

    mininmal_subcriber = MinimalService()
    rclpy.spin(mininmal_subcriber)

    mininmal_subcriber.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
