# CS685 Final Project – Natural Language to PDDL

## Overview

This component translates natural language robot instructions into PDDL goal expressions using spaCy and deterministic command and object matching. It is designed for the group's `any-task` PDDL domain and can run independently of ROS2 and MuJoCo.

The translator reads the domain predicates and types and the current problem's object inventory. It validates the requested objects, resolves references, and returns the desired final state. The planner is responsible for determining the actions needed to achieve that state.

## Installation

From the directory containing the NLP scripts, install spaCy and its English language model in the Python environment used by the project:

```bash
python3 -m pip install spacy
python3 -m spacy download en_core_web_sm
```

For the optional GUI on Ubuntu/WSL:

```bash
sudo apt install python3-tk
```

Verify the installation:

```bash
python3 -m spacy info
python3 -c "import spacy; spacy.load('en_core_web_sm'); print('Model loaded')"
```

No other third-party Python packages are required by these scripts. Exact spaCy and model versions have not yet been pinned; use `python3 -m spacy info` to compare environments if needed.

## Files

| File | Purpose |
| --- | --- |
| `spacy_to_pddl.py` | Natural language translator, Python API, CLI and GUI |
| `xml_to_pddl.py` | Optional MuJoCo XML object extraction for testing |
| `domain.pddl` | Group's PDDL domain (use the raw PDDL file) |
| `problem.pddl` | Current world/problem file; sample file used during development |
| `problem_test.pddl` | Generated XML-based test inventory; can be regenerated |

## Integration with the planner

Import the translator from Python. Ensure the directory containing `spacy_to_pddl.py` is on the Python import path.

```python
from spacy_to_pddl import generate_goal

instruction = 'Pick up the jam jar'

try:
    goal = generate_goal(instruction, 'domain.pddl', 'problem.pddl')
    print(goal)
except (ValueError, OSError) as exc:
    print(f'Translation failed: {exc}')
```

Expected output, assuming `jam_jar` is declared as an item:

```lisp
(and (holding jam_jar))
```

### Interface contract

```python
generate_goal(instruction, domain_file, problem_file)
```

- `instruction`: natural language command string.
- `domain_file`: path to the PDDL domain file.
- `problem_file`: path to a PDDL problem containing the current object inventory.
- Return value: a string containing the PDDL goal expression, including `(and ...)` but excluding the `:goal` wrapper.
- Invalid or ambiguous instructions normally raise `ValueError`; file access failures can raise `OSError`. A missing spaCy installation or language model must be fixed in the Python environment.

The problem builder should insert the returned expression into the problem's goal section. For example:

```python
goal_section = f'(:goal {goal})'
```

Result:

```lisp
(:goal (and (holding jam_jar)))
```

The translator does not modify the input domain or problem file, start ROS2, launch the GUI on import, or invoke the planner. The team should supply an up-to-date problem file with objects and initial-state facts before planning. The translator uses the object declarations, not the initial-state facts, to resolve commands.

## Running independently

Run from the NLP directory, or provide explicit file paths.

### GUI

```bash
python3 spacy_to_pddl.py
```

A popup prompts for a robot instruction. Invalid instructions display an error and allow another attempt. A successful translation is printed to the terminal and the program exits. Cancel exits without a goal.

### Command line

```bash
python3 spacy_to_pddl.py "Pick up the jam jar" domain.pddl problem.pddl
```

The default files are `domain.pddl` and `problem.pddl` in the current working directory. Explicit `--domain` and `--problem` options are also supported.

## Optional XML testing mode

XML testing is disabled by default. It is intended to test the NLP component without waiting for the perception/world-model pipeline.

```bash
python3 spacy_to_pddl.py --use-xml
```

The default XML location is:

```text
~/ament_ws/src/cs685_fall26_materials/casas/large_house/large_house.xml
```

To use a different location:

```bash
python3 spacy_to_pddl.py --use-xml --xml-file /path/to/large_house.xml
```

CLI testing is also supported:

```bash
python3 spacy_to_pddl.py "Grab the milk" --use-xml
```

The XML module extracts movable items, surfaces and containers and writes `problem_test.pddl` in the current directory. The original `problem.pddl` is not overwritten. XML mode replaces the selected problem input with this generated inventory.

To inspect the inventory independently:

```bash
python3 xml_to_pddl.py ~/ament_ws/src/cs685_fall26_materials/casas/large_house/large_house.xml
```

Add `--generate-pddl` to that command to write the test problem without launching the translator.

The development large-house XML produced 3 items, 13 surfaces and 35 containers (51 total). This count is environment-specific.

**Important:** The generated test problem contains object declarations but no initial-state facts or waypoints. It is for translation testing, not executable robot planning. XML extraction uses scene-specific naming and joint conventions and does not recursively process external XML includes.

## Supported instructions

| Intent | Example | Goal predicate |
| --- | --- | --- |
| Pick up | Grab the jam jar | `holding` |
| Place on surface | Put the milk on the coffee table | `on` |
| Place in container | Put the jam jar in cabinet 1 left | `in` |
| Open | Open the microwave | `open` |
| Close | Close cabinet 1 left | `closed` |
| Search | Search the bookshelf | `searched` |
| Navigate | Go to kitchen wp | `robot-at` |

All referenced objects must exist with compatible types in the supplied problem. Navigation requires declared waypoints and is not available with the XML-only inventory.

## Multiple instructions

Example using the large-house test inventory:

```text
Pick up the jam jar, put it in cabinet 1 left, and close the cabinet.
```

Output:

```lisp
(and (in jam_jar cabinet_1_left) (closed cabinet_1_left))
```

Intermediate states such as holding the jar are replaced by the later desired placement state. The translator also tracks recent references by object type to resolve pronouns and certain definite references. Exact object identifiers take precedence over partial word matches.

## Suggested smoke tests

Use XML testing mode for these examples.

| Instruction | Expected result |
| --- | --- |
| Pick up the jam jar | `(and (holding jam_jar))` |
| Grab the milk | `(and (holding milk))` |
| Close cabinet 1 left | `(and (closed cabinet_1_left))` |
| Open the microwave, then close it | `(and (closed microwave_right))` |
| Pick up the jam jar, then put it on the coffee table | `(and (on jam_jar coffee_table))` |
| Open the cabinet | Ambiguous object error |
| Open the jam jar | No compatible object error |
| Pick up the milk and pick up the jam jar | Multiple held items error |

## Current limitations and integration status

- The translator is rule-based and domain-specific; it does not support arbitrary English or arbitrary PDDL domains.
- Negative instructions and unresolved object references are rejected. Ambiguous objects generally require a more specific name.
- Object matching relies on identifier words rather than a general synonym or spatial reasoning system.
- Goals describe final states, not mandatory action histories. For example, opening and then closing a container reduces to a closed-container goal; the planner may do nothing if it is already closed.
- Source descriptions in placement instructions can be resolved but are not enforced as initial-state facts.
- The translator validates predicate names, argument counts and types, but does not establish reachability, physical feasibility or plan existence.
- Core translation and XML testing have been tested in the development WSL environment. End-to-end integration with the group's planner and robot executor is still pending.
