import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from air_lab_interfaces.msg import Goal, Goals
from transformers import pipeline
from .nlp_config import (SYNONYMS, BERT_LABELS, LABEL_TO_INTENT, FILLERS, PRIORITY, PREPOSITIONS, SPLITTERS, BERT_MODEL, MIN_CONFIDENCE, ROBOT_INTENTS)

# # Rule-based synonyms
# GOTO_SYM = ['go to', 'goto', 'navigate to', 'take me to', 'head to',
#             'move to', 'drive to', 'visit', 'proceed to', 'make for']
# BRING_SYM = ['bring', 'get me', 'fetch', 'grab', 'carry', 'import',
#              'retrieve', 'pass', 'return', 'provide']
# EXPLORE_SYM = ['explore', 'look around', 'wander', 'search', 'scout', 'roam']

# MOTIVATE = ['']

# PREPOSITION = [" to ", " for ", " into ", " toward "]

# # BERT CONFIGS
# # CANDIDATE_LABELS = ['goto', 'bring', 'explore', 'greeting', 'goodbye']
# MINCONF = 0.35

# CANDIDATE_LABELS = [
#     'navigate to a location or person',
#     'fetch or deliver an object',
#     'explore or search the environment',
#     'greeting or salutation',
#     'farewell or goodbye',
#     'remind someone of something',
#     'find or locate a lost object',
#     'check the availabilty or status of a room or person',
#     'deliver a verbal message or reminder to someone'
# ]

# Map descriptive labels back to intent types
# LABEL_TO_INTENT = {
#     'navigate to a location or person': 'goto',
#     'fetch or deliver an object': 'bring',
#     'explore or search the environment': 'explore',
#     'remind someone of something': 'remind',
#     'find or locate a lost object': 'find',
#     'deliver a verbal message or reminder to someone': 'remind',
#     'greeting or salutation': 'greeting',
#     'check the availabilty or status of a room or person': 'check'
# }

# clean text
def clean_text(text):

    text = text.lower()
    for f in sorted(FILLERS, key=len, reverse=True):
        text = text.replace(f, '')
    return text.strip()

def parse_single_command(text):
    text = text.strip().lower().rstrip('!,.')
    goal = Goal()

    # --- implicit bring ---
    if text.startswith("i need") or text.startswith("i want"):
        obj = text.replace("i need", "").replace("i want", "").strip()
        if obj:
            goal.type = 'bring'
            goal.object = obj.title()
            goal.destination = 'User'
            return goal
    
    for intent, synonyms in SYNONYMS.items():
        for syn in sorted(synonyms, key=len, reverse=True):
            if text.startswith(syn):
                remainder = text[len(syn):].strip()
                goal.type = intent
                if intent == 'goto':
                    goal.destination = remainder.replace("'s office", '').replace(' office', '').strip().title()
                    goal.object = ''
                elif intent == 'bring':
                    for prep in PREPOSITIONS:
                        if prep in remainder:
                            parts = remainder.split(prep, 1)
                            goal.object = parts[0].strip().title()
                            goal.destination = parts[1].strip().title()
                            return goal
                    goal.object = remainder.title()
                    goal.destination = 'User'
                elif intent == 'explore':
                    goal.object = ''
                    goal.destination = ''
                elif intent == 'remind':
                    for split_kw in ['that', 'their', 'about', 'to']:
                        if split_kw in remainder:
                            parts = remainder.split(split_kw, 1)
                            goal.destination = parts[0].strip().title()
                            goal.extra = parts[1].strip()
                            return goal
                    goal.destination = remainder.title()
                    goal.object = ''
                elif intent == 'find':
                    goal.object = remainder.title()
                    goal.destination = ''
                elif intent == 'check':
                    goal.destination = remainder.title()
                    goal.object = ''
                return goal
    return None
                        

# split commands
def parse_text_command(text):

    fragments = [text]
    for splitter in SPLITTERS:
        new_fragments = []
        for fragment in fragments:
            new_fragments.extend(fragment.lower().split(splitter))
        fragments = new_fragments
    return [f.strip() for f in fragments if f.strip()]


# extract entity
def extract_entities(text, intent):
    text = text.lower().strip()
    synonyms = SYNONYMS.get(intent, [])

    if intent == 'goto':
        for sym in sorted(synonyms, key=len, reverse=True):
            if sym in text:
                remainder = text.replace(sym, '').strip()
                remainder = remainder.replace("'s office", '').replace(' office', '').strip()
                return remainder.title(), 'User'
        return text.replace('office', '').strip().title(), 'User'
    
    elif intent == 'bring':
        for sym in sorted(synonyms, key=len, reverse=True):
            if sym in text:
                remainder = text.replace(sym, '').strip()
                for prep in PREPOSITIONS:
                    if prep in remainder:
                        parts = remainder.split(prep, 1)
                        obj = parts[0].strip().title()
                        dest = parts[1].strip().title()
                        return obj, dest
                else:
                    return remainder.title(), 'User'
        return text.replace('office', '').strip().title(), 'User'
    
    return '', 'User'

# priority system
def detect_priority(text, intent):
    text = text.lower()
    if any(w in text for w in PRIORITY['high']):
        return 1
    if any(w in text for w in PRIORITY['low']):
        return 3
    return PRIORITY['intent_defaults'].get(intent, 2)


class BertTextToGoals(Node):

    def __init__(self):
        super().__init__('bert_text_to_goals')

        self.get_logger().info('Loading BERT...')
        self.classifier = pipeline(
            'zero-shot-classification',
            model=BERT_MODEL
        )
        self.get_logger().info('Model loaded')

        self.subscription = self.create_subscription(
            String, 
            'text_command', 
            self.listener_callback, 10)
        
        self.subscription
        self.publisher = self.create_publisher(Goals,
                                               'goals_requests', 10)
        self.get_logger().info('TextToGoals Ready for command')

    def listener_callback(self, msg):
        self.words = msg.data.strip()
        self.get_logger().info('I heard: "%s"' % self.words)

        fragments = parse_text_command(self.words)

        goals = []
        
        for fragment in fragments:
            
            
            rule_based_goal = parse_single_command(fragment)

            if rule_based_goal:
                self.get_logger().info("Ruled-based match used")
                goals.append(rule_based_goal)
                continue
            
            if any(fragment.startswith(syn) for syn in SYNONYMS.get('bring', [])):
                self.get_logger().info("Fast-path bring detected")
                goal = Goal()
                goal.type = 'bring'
                
                obj, dest = extract_entities(fragment, 'bring')
                goal.object = obj
                goal.destination = dest
                
                goals.append(goal)
                continue
            
            self.get_logger().info(f'Classifying fragment: "{fragment}"')
            result = self.classifier(fragment, candidate_labels = BERT_LABELS)
            label = result['labels'][0]
            intent = LABEL_TO_INTENT.get(label, None)
            if intent is None:
                continue
            conf = result['scores'][0]

            self.get_logger().info(
                f'intent: {intent} (confidence: {conf:.3f})')
            
            if conf < MIN_CONFIDENCE:
                self.get_logger().warn(
                    f'Low confidence {conf:.3f} for "{fragment}", skipping'
                )
                continue
            if intent not in ROBOT_INTENTS:
                self.get_logger().info(f'Non-robot intent: {intent}, skipping')
                continue

            goal = Goal()
            goal.type = intent
            goal.priority = detect_priority(fragment, intent)
            self.get_logger().info(f'Priority: {goal.priority}')
            goal.extra = ''
 
            if intent == 'explore':
                goal.object =''
                goal.destination = ''
            else:
                cleaned = clean_text(fragment)
                self.get_logger().info(f'Cleaned fragment: {cleaned}')
                
                parsed = parse_single_command(cleaned)
                if parsed:
                    goal.object = parsed.object
                    goal.destination = parsed.destination
                    goal.extra = parsed.extra if hasattr(parsed, 'extra') else ""
                else:
                    obj_or_dest, dest = extract_entities(cleaned, intent)
                    if intent == 'goto':
                        goal.object = ''
                        goal.destination = obj_or_dest
                    elif intent == 'bring':
                        goal.object = obj_or_dest
                        goal.destination = dest


            self.get_logger().info(
                f' Goal -> type={goal.type} object={goal.object} destination={goal.destination}'
            )
            goals.append(goal)
            
        if not goals:
                self.get_logger().warn(f'No goals extracted from: "{self.words}"')
                return        
        goals_msg = Goals()
        goals_msg.goals = goals
        self.publisher.publish(goals_msg)
        self.get_logger().info(f'Published {len(goals)} goal(s)')



def main(args=None):
    print('Hi from BERT.')
    rclpy.init(args=args)

    mininmal_subcriber = BertTextToGoals()
    rclpy.spin(mininmal_subcriber)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
