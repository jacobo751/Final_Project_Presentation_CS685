# CS685 Final Project - NLP and Planner Integration

## Where I am at

I've completed the spaCy portion of the project and connected it to the planner we used in Milestone III. The idea is to take an instruction from the user, determine the desired PDDL goal, and let the planner figure out how to get there. I also added a popup so we don't have to enter the instruction as a command-line argument.

I've tested the translation with individual commands and multiple commands, and Fast Downward successfully generated the plan to pick up the jam jar using a manually defined initial state. I have not connected the generated plan to the actual robot executor yet. I wanted to leave that part open so we can integrate it with what the rest of the group is working on rather than duplicate the work.

## Setup

I'm running this in Ubuntu 22.04 under WSL with ROS2 Humble. For the NLP portion, install the following in the Python environment you are using:

```bash
python3 -m pip install -r requirements.txt
python3 -m spacy download en_core_web_sm
sudo apt install python3-tk
```

The last command is for the popup. The planner demonstration also requires Unified Planning and the Fast Downward engine from Milestone III. If those are not installed, the packages to install are `unified-planning` and `up-fast-downward`. I have not pinned package versions yet.

## Files

| File | What it does |
| --- | --- |
| `spacy_to_pddl.py` | Translates the instruction into a PDDL goal. Also contains the popup. |
| `xml_to_pddl.py` | Extracts the object inventory from the MuJoCo XML for testing. |
| `task_controller.py` | Connects the popup, translator, problem generation and planner. |
| `domain.pddl` | Our shared `any-task` domain. |
| `problem.pddl` | Sample initial world state for the jam jar test. |
| `problem_test.pddl` | Generated XML inventory for translation testing only. |
| `planner.py` | Reference planner from Milestone III with the naming workaround. |
| `large_house.xml` | Scene snapshot for inventory testing. |
| `requirements.txt` | Python dependencies (not version pinned). |
| `problem_generated.pddl` | Generated planning problem containing the user's goal. |

My local test directory was `~/ament_ws/src/cs685_nlp`. For this handoff I included a local copy of the Milestone III reference planner and the house XML, so we can run the demonstration from this folder without those sibling directories. The XML is for inventory testing only, not a standalone simulator model.

## Running the tests

From the directory containing the scripts:

```bash
python3 task_controller.py
```

Enter `Pick up the jam jar` in the popup. With the sample problem, the expected result is:

```text
Generated goal: (and (holding jam_jar))
Actions ready for execution:
grab-from-surface(jam_jar, kitchen_counter, kitchen_wp)
```

This prints the plan; it does not move the robot. The simulator does not need to be running for this test.

The other options are:

```bash
python3 task_controller.py --cli
python3 task_controller.py --use-xml
python3 task_controller.py --use-xml --cli
```

The XML option defaults to the included `large_house.xml`. We can also specify another file:

```bash
python3 task_controller.py --use-xml --xml-file /path/to/large_house.xml
```

The XML test extracted 51 objects from our house (3 items, 13 surfaces and 35 containers). It writes a separate `problem_test.pddl` and does not overwrite the normal problem. Try the following instruction in XML mode:

```text
Pick up the jam jar, put it in cabinet 1 left, and close the cabinet.
```

Expected goal:

```lisp
(and (in jam_jar cabinet_1_left) (closed cabinet_1_left))
```

XML mode intentionally skips the planner. Right now it only generates the object inventory, not the initial state or navigation waypoints. The parser is based on our scene's naming conventions and does not recursively load external XML includes.

## How to integrate my portion with the rest of the project

There are two functions that the rest of the project needs to know about. If we already have an instruction string, use:

```python
from spacy_to_pddl import generate_goal

goal = generate_goal(instruction, domain_file, problem_file)
```

If we want to use the popup instead, use:

```python
from spacy_to_pddl import prompt_for_goal

goal = prompt_for_goal(domain_file, problem_file)
if goal is None:
    return  # User cancelled (inside the calling function)
```

Make sure the NLP directory is on the Python import path. Both functions return the goal expression, including `(and ...)` but without the `:goal` wrapper. Invalid or ambiguous instructions raise `ValueError` in the direct API; the popup handles those errors and lets the user try again. File and dependency errors also need to be handled by the caller.

The problem builder can then use the returned value to replace the existing goal section:

```python
goal_section = f'(:goal {goal})'
```

The `build_problem()` function in `task_controller.py` is an example of how I did this without overwriting the original problem. The current controller uses fixed sample file paths, so the final integration should use the current world model instead.

## What we still need from the other components

### World model / perception

Before calling the translator, we need a problem file containing the current object inventory. The object names and types need to match what we use in the domain. Before calling the planner, we also need the initial-state facts.

For example:

```lisp
(:init
    (robot-at kitchen_wp)
    (near kitchen_counter kitchen_wp)
    (on jam_jar kitchen_counter)
    (hand-empty)
    (unsearched kitchen_counter)
)
```

This is the sample state I used for testing, not a state obtained from live perception. For the full house we also need container states, item locations, waypoints, and valid routes. The executor needs a way to map the symbolic waypoint and object names to actual poses or perception targets.

The translator only needs the object declarations to resolve the instruction. It does not determine where an object is or whether it is reachable. If an object hasn't been identified yet, we need to coordinate how the system discovers it and retries translation or planning. Our current search actions mark receptacles as searched but do not discover new item-location facts by themselves.

### Planner

I used the `solve_pddl(domain_file, problem_file)` function from Milestone III as a reference. It returns a Unified Planning plan or `None` if no plan was found. The final planner can use the same interface or replace it.

One issue I ran into was that the domain has both a predicate and an action named `open`. Unified Planning rejected the duplicate name. For my local test I added this before parsing the problem:

```python
import unified_planning as up
up.environment.get_environment().error_used_name = False
```

This disables the name-conflict error globally in that process. We should agree as a group whether to keep that workaround or rename the action consistently. Also make sure `domain.pddl` is the raw PDDL file and not the HTML page from GitHub.

### Robot execution

Once the planner returns a plan, the execution component needs to go through the actions in order and call the appropriate robot skills. With Unified Planning we can get the action name and arguments directly:

```python
for action in plan.actions:
    name = action.action.name
    parameters = [str(p) for p in action.actual_parameters]
    # Dispatch to the appropriate robot skill here.
```

Our domain currently defines these actions:

| Action | What the executor needs to do |
| --- | --- |
| `move` | Navigate to the destination waypoint. |
| `grab-from-surface` | Locate and pick up the item from the surface. |
| `grab-from-container` | Pick up the item from the open container. |
| `put-down` | Place the held item on the surface. |
| `put-in` | Place the held item inside the open container. |
| `open` / `close` | Operate the container. |
| `search-surface` / `search-container` | Inspect the receptacle and report observations. |

We should verify that each action succeeds before applying its PDDL effects or moving on to the next action. If an action fails, stop, update the world state as appropriate and replan. We shouldn't silently skip unsupported actions.

For the jam jar, we already have the Milestone V grasping code in `cs685_cv`. It can be invoked with `ros2 run cs685_cv grab` when the simulator and ArUco detector are running. The existing `grab.launch.py` automatically starts the grasp, so we shouldn't use it to start perception ahead of planning. The original grasp entry point logs success or failure but does not propagate that as a process exit code. If we reuse it through subprocess, we need to fix that or provide another reliable result interface. The existing grasp check is a heuristic, not independent visual confirmation. It was tested on the jam jar, not arbitrary items.

## Possible extension to the XML test

I think we could use the XML to build a more complete test world without waiting for perception. We would need to calculate world-space transforms, determine which objects are on surfaces or inside containers, establish initial joint and gripper states, and generate valid navigation waypoints and routes. Some of this can be obtained from the cabinet boundary sites already in the XML. Other parts need runtime data or navigation checks.

I would keep this separate from the translator. It would be a simulator ground-truth test, not a replacement for perception, since the XML can reveal hidden objects and does not track changes during execution. This extension is not implemented yet.

## Current limitations

The NLP is rule-based and specific to our domain. It supports pickup, placement, opening, closing, searching and navigation to declared waypoints. It does not support arbitrary English or resolve every possible synonym. Multiple instructions are converted into the desired final state, not a mandatory sequence of actions. For example, opening and then closing an already closed cabinet may result in an empty plan. The planner decides the order of actions.

My suggestion is that we first connect the components using the jam jar test, verify each part independently, and then expand to moving an item between locations and using a cabinet. The main thing we need to agree on is the interface between the world model, problem builder, planner and executor. The NLP functions should not need to know how the robot physically performs any of the actions.
