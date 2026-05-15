# NLP Command Interpreter for an Office Assistant Robot

A ROS2 system for a TurtleBot4 simulator that converts natural language commands such as *"Go to Anna's office and bring me a coffee"* into structured, executable robot tasks. Built as coursework for **TDDE05 — Foundations of AI and Machine Learning for Autonomous Robotics** at Linköping University.

The headline contribution is a **comparison between a rule-based parser and a BERT zero-shot intent classifier** for the same natural language interface, integrated end-to-end with a multi-threaded ROS2 task execution framework.

---

## What this project does

1. A user types a command (e.g. *"Bring me a coffee from the kitchen"*).
2. The NLP layer extracts the **intent** (`goto`, `bring`, `explore`) and **entities** (destination, object).
3. The decision node queries a **semantic knowledge base (RDF / SPARQL)** for object and person locations.
4. A **Task Specification Tree (TST)** is generated as JSON and dispatched to the task executor.
5. A **multi-threaded TST executor** runs the plan: undock → navigate → record observations → dock, calling Nav2 actions and publishing speed limits as needed.

---

## System architecture
┌──────────────────┐      ┌──────────────────┐      ┌──────────────────┐
│  text_command    │─────▶│  text_to_goals   │─────▶│   goals_request  │
│  (user input)    │      │   (rule-based)   │      │   (Goals.msg)    │
└──────────────────┘      └──────────────────┘      └──────────────────┘
OR                         │
┌──────────────────┐                │
│ bert_text_to_    │                │
│ goals (BERT 0-   │                │
│ shot classifier) │                │
└──────────────────┘                │
▼
┌──────────────────┐      ┌──────────────────┐      ┌──────────────────┐
│   kdb_server     │◀────▶│    decision      │─────▶│  /execute_tst    │
│  (RDF + SPARQL)  │      │    (planner)     │      │   (service)      │
└──────────────────┘      └──────────────────┘      └──────────────────┘
│
▼
┌──────────────────┐
│  tst_executor    │
│ (MultiThreaded)  │
└──────────────────┘
│
┌─────────────────┬────────────────────┼──────────────────┬─────────────────┐
▼                 ▼                    ▼                  ▼                 ▼
┌────────────┐   ┌──────────────┐   ┌────────────────┐   ┌────────────┐   ┌──────────────┐
│ UndockExec │   │ DriveToExec  │   │ ExploreExec    │   │ DockExec   │   │ RecordSem... │
└────────────┘   └──────────────┘   └────────────────┘   └────────────┘   └──────────────┘

---

## Repository layout
nlp-robot-command-interpreter/
├── nlp/                       Natural language understanding
│   ├── text_to_goals.py         Rule-based parser (synonyms, conjunctions)
│   ├── bert_text_to_goals.py    BERT zero-shot classifier (BART-MNLI)
│   └── decision.py              Bridges NLP output → SPARQL → TST
│
├── tst_framework/             Task execution
│   ├── tst_executor.py          Multi-threaded service node
│   ├── TSTGenerator.py          Programmatic TST construction
│   ├── generate_human_tst.py    Standalone TST file generation
│   └── executors/
│       ├── dock_executor.py
│       ├── undock_executor.py
│       ├── DriveToExecutor.py     Nav2 action + speed limit publisher
│       ├── ExploreExecutor.py     Random navigation goals
│       └── RecordSemanticExecutor.py  Object → tf2 → SPARQL insert
│
├── navigation/                Lab 2 — direct robot control
│   ├── lab2_node.py             Odometry-based parameterised motion
│   └── random_exploration.py    Nav2 client for random goals
│
├── perception/                Lab 4 — semantic visualisation
│   └── visualise_semantic_objects.py   RViz2 MarkerArray publisher
│
├── interfaces/                Custom ROS2 messages and services
│   ├── ExecuteTst.srv
│   ├── Goal.msg
│   └── Goals.msg
│
└── examples/goals/            Sample generated TST JSON files

---

## Technical highlights

**Multi-threaded ROS2 service execution.** The TST executor uses `MultiThreadedExecutor` with **reentrant callback groups** so that abort, stop, pause, and resume services remain responsive while the long-running `execute_tst` callback runs. Each executor node also spawns its own internal executor to handle Nav2 action client callbacks without blocking the parent.

**Semantic perception pipeline.** The `RecordSemanticExecutor` subscribes to a custom `/semantic_sensor` topic (PointStamped + class label), transforms each observation from the sensor frame to the `map` frame using **tf2** (requires `tf2_geometry_msgs` to register `PointStamped` with the transform system), checks for duplicate UUIDs, and inserts new observations into an **RDF triplestore** using Turtle syntax via the `ros_kdb` service. A separate visualisation node queries the database with **SPARQL** every two seconds and publishes a `MarkerArray` to RViz2.

**Two-approach NLP comparison.** The rule-based parser uses keyword and synonym matching plus conjunction splitting (`" and then "`, `" and "`, etc.) to support multi-command sentences. The BERT approach uses `facebook/bart-large-mnli` for zero-shot classification against descriptive candidate labels (e.g. `"navigate to a location"` rather than `"goto"`) — the descriptive labels significantly outperformed single-word labels in the evaluation.

**Decision layer with spatial reasoning.** The decision node queries the RDF store for locations matching the parsed entities (e.g. *"find the closest coffee machine to Elin's office"*), computes nearest matches via Euclidean distance, generates a TST JSON file on disk, and invokes `/execute_tst` to dispatch it.

---

## Results — rule-based vs BERT

A small evaluation set was used covering single-intent commands, multi-intent commands, paraphrases, and out-of-domain inputs. Quantitative results are being finalised; qualitative findings are summarised below.

| Aspect                       | Rule-based              | BERT zero-shot                |
|------------------------------|-------------------------|-------------------------------|
| Strict patterns              | High accuracy           | High accuracy                 |
| Paraphrased commands         | Often fails             | Handles well                  |
| Multi-intent (`A and then B`)| Handled via splitter    | Requires separate split step  |
| Inference latency            | < 1 ms                  | ~40 s (CPU, BART-MNLI)        |
| Training data required       | None                    | None (zero-shot)              |
| Tuning                       | Synonym list maintenance| Candidate label phrasing      |

**Key finding:** descriptive candidate labels (e.g. `"navigate to a person or place"`) substantially outperform terse labels (e.g. `"goto"`) for zero-shot classification — the model exploits the label's natural language content as part of its inference.

Full methodology, evaluation table, and discussion will be available in the individual scientific report once finalised.

---

## Stack

- **ROS2 Humble** (Python `rclpy`)
- **Nav2** for navigation and costmap planning
- **tf2** for coordinate transforms
- **TstML** (provided by the course) for the TST node model registry
- **`ros_kdb`** (provided by the course) — RDF triplestore service with SPARQL endpoint
- **Hugging Face Transformers** — `facebook/bart-large-mnli` for zero-shot classification
- **Apptainer** containerised environment running on the LiU ThinLinc cluster
- **TurtleBot4 simulator** (Ignition Gazebo)

---

## Attribution

This project was developed for **TDDE05** at Linköping University, 2026.

- **Labs 2, 3, 4** (navigation, TST framework, semantic perception) were completed as **pair work with Marius**.
- **Lab 5 and the project phase NLP layer** (`text_to_goals.py`, `bert_text_to_goals.py`, `decision.py`, the rule-based vs BERT comparison, and the individual scientific report) are my **individual contribution**.
- Other team members in the project phase worked on separate extensions — human-aware planning, exploration improvements, and an extended decision node — which are **not included** in this repository.
- Course staff provided the simulator environment, `TstML` framework, `ros_kdb` server, message/service skeletons, and Apptainer container definitions. None of that infrastructure is redistributed here; only the code I wrote.

---

## Not directly runnable here

This repository is a **portfolio extract**, not a buildable ROS2 workspace. Running the system end-to-end requires the LiU course infrastructure (TstML, kdb_server, the TurtleBot4 simulator setup, the Apptainer image). The files are organised for **reading and review**, not deployment.

If you'd like a demonstration or a walkthrough of any specific component, get in touch — I'm happy to talk through it.

---

## Contact

**Charles Uchenna Odinkaru**
M.Sc. Computer Science, Linköping University
[LinkedIn](https://linkedin.com/in/charles-uchenna-odinkaru-862a9323b) · charlesuche139@gmail.com
