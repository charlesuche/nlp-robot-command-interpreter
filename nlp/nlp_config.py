# nlp_config.py
# Central configuration for NLP module — edit here, not in nodes

# ─── Intent synonyms (rule-based) ───────────────────────────────
SYNONYMS = {
    'goto': [
        'go to', 'goto', 'navigate to', 'take me to', 'head to',
        'move to', 'drive to', 'visit', 'proceed to', 'make for',
        'escort me to', 'lead me to'
    ],
    'bring': [
        'bring', 'get me', 'fetch', 'grab', 'carry', 'bring me',
        'retrieve', 'pass', 'provide', 'deliver', 'fetch me',
    ],
    'explore': [
        'explore', 'look around', 'wander', 'search',
        'scout', 'roam', 'patrol', 'survey'
    ],
    'remind': [
        'remind', 'notify', 'tell', 'inform',
        'alert', 'let know', 'send message to'
    ],
    'find': [
        'find', 'locate', 'search for', 'look for',
        'where is', 'have you seen', 'track down'
    ],
    'check': [
        'check', 'is the', 'is there', 'see if',
        'find out if', 'how is', 'what is the status of'
    ]
}

# ─── BERT candidate labels ───────────────────────────────────────
BERT_LABELS = [
    'navigate to a location or person',
    'fetch or deliver an object',
    'explore or search the environment',
    'deliver a verbal message or reminder to someone',
    'find or locate a lost object',
    'check the availability or status of a room or person',
    'greeting or salutation',
    'farewell or goodbye'
]

# ─── Label to intent mapping ─────────────────────────────────────
LABEL_TO_INTENT = {
    'navigate to a location or person':                    'goto',
    'fetch or deliver an object':                          'bring',
    'explore or search the environment':                   'explore',
    'deliver a verbal message or reminder to someone':     'remind',
    'find or locate a lost object':                        'find',
    'check the availability or status of a room or person':'check',
    'greeting or salutation':                              'greeting',
    'farewell or goodbye':                                 'goodbye'
}

# ─── Filler words to strip ───────────────────────────────────────
FILLERS = [
    # visitor phrases — longest first
    'a visitor is here to see', 'visitor is here to see',
    'is here to see', 'there is a visitor for',
    # urgency
    'urgently', 'immediately', 'asap', 'right now', 'emergency',
    # politeness
    'would you please', 'can you please', 'could you please',
    'i need you to', 'i want you to', 'i would like you to',
    'i would like', 'i need a', 'i need', 'i want',
    'please', 'can you', 'could you', 'would you',
    # articles/connectors
    'a or', 'or is'
]

# ─── Priority keywords ────────────────────────────────────────────
PRIORITY = {
    'high': [
        'urgent', 'emergency', 'immediately',
        'right now', 'asap', 'visitor', 'is here'
    ],
    'low': [
        'when you can', 'later', 'eventually', 'no rush'
    ],
    # default priority per intent
    'intent_defaults': {
        'goto':    1,
        'bring':   2,
        'remind':  2,
        'find':    2,
        'check':   2,
        'explore': 3
    }
}

# ─── Prepositions for entity extraction ──────────────────────────
PREPOSITIONS = [' to ', ' for ', ' into ', ' toward ']

# ─── Command splitters ────────────────────────────────────────────
SPLITTERS = [
   ' and then ', ' and ', ' then ',
        ' also ', ', ', ' after that ', ' next '
]

# ─── BERT settings ────────────────────────────────────────────────
BERT_MODEL = 'facebook/bart-large-mnli'
MIN_CONFIDENCE = 0.35

# ─── Robot intents (non-robot intents are filtered out) ──────────
ROBOT_INTENTS = ['goto', 'bring', 'explore', 'remind', 'find', 'check']