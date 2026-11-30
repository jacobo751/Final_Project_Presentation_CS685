"""Domain-specific natural language to PDDL goal translator."""
import re
import json
from pathlib import Path
from functools import lru_cache
import spacy


@lru_cache(maxsize=1)
def load_model():
    return spacy.load('en_core_web_sm')


def read_pddl(path):
    text = Path(path).read_text(encoding='utf-8')
    # Also accept the GitHub HTML snapshot supplied during development.
    if text.lstrip().startswith('<'):
        match = re.search(r'rawLines:\$R\[\d+\]=(\[.*?\]),colorizedLines', text, re.S)
        if not match:
            raise ValueError('Use a raw PDDL file, not an HTML page.')
        text = '\n'.join(json.loads(match.group(1)))
    return re.sub(r';[^\n]*', '', text).lower()


def typed_names(text):
    result, pending = {}, []
    tokens = iter(text.split())
    for token in tokens:
        if token == '-':
            kind = next(tokens)
            result.update((name, kind) for name in pending)
            pending = []
        else:
            pending.append(token)
    result.update((name, 'object') for name in pending)
    return result


def section(text, name):
    match = re.search(r'\(:' + name + r'\b([^()]*)\)', text)
    if not match:
        raise ValueError(f'Missing :{name} section')
    return match.group(1)


def is_type(actual, expected, parents):
    while actual:
        if actual == expected:
            return True
        actual = parents.get(actual)
    return False


def generate_goal(instruction, domain_file, problem_file):
    domain, problem = read_pddl(domain_file), read_pddl(problem_file)
    parents = typed_names(section(domain, 'types'))
    objects = typed_names(section(problem, 'objects'))
    block = domain.split('(:predicates', 1)[1].split('(:action', 1)[0]
    predicates = {name: list(typed_names(args).values())
                  for name, args in re.findall(r'\(([\w-]+)\s*([^()]*)\)', block)}
    nlp = load_model()
    verbs = {'grab': 'holding', 'pick': 'holding', 'lift': 'holding',
             'take': 'holding', 'go': 'robot-at', 'move': 'robot-at',
             'navigate': 'robot-at', 'open': 'open', 'close': 'closed',
             'shut': 'closed', 'search': 'searched', 'inspect': 'searched',
             'put': 'place', 'place': 'place'}
    references = {}
    goals = {}

    def resolve(words, expected):
        definite = bool(words and words[0] == 'the')
        words = [w for w in words if w not in {'the', 'a', 'an', 'please', 'up', 'down', 'to'}]
        if words == ['it']:
            if expected in references:
                return references[expected]
            raise ValueError('Unclear reference: it')
        # Prefer an exact identifier before trying partial word matches.
        exact = '_'.join(words)
        if exact in objects and is_type(objects[exact], expected, parents):
            return exact

        query = set(words)
        matches = []
        for name, kind in objects.items():
            if not is_type(kind, expected, parents):
                continue
            parts = set(re.split(r'[_-]', name))
            if query and query <= parts:
                matches.append(name)
        if len(matches) > 1 and references.get(expected) in matches:
            # A generic definite reference can refer to the last named object.
            if definite and (words == [expected] or words in [['cabinet'], ['drawer']]):
                return references[expected]
        if len(matches) != 1:
            raise ValueError(f'Cannot uniquely resolve {" ".join(words)!r}: {matches}')
        return matches[0]

    # Split only at explicit command boundaries; unsupported clauses fail.
    action_words = '|'.join(verbs)
    clauses = re.split(
        r'\s*(?:,?\s+then\s+|,?\s+and\s+(?:then\s+)?(?=(?:' + action_words +
        r')\b)|,\s*(?=(?:' + action_words + r')\b)|[;.!?]+)\s*',
        instruction.lower().strip())
    for clause in filter(str.strip, clauses):
        doc = nlp(clause)
        if any(t.dep_ == 'neg' or t.lower_ in {'not', 'never', "n't"} for t in doc):
            raise ValueError('Negative instructions are not supported')
        candidates = [t for t in doc if t.lemma_ in verbs and t.pos_ == 'VERB']
        if not candidates and len(doc) > 0:
            if doc[0].lower_ in verbs:
                candidates = [doc[0]]
        if len(candidates) != 1:
            raise ValueError(f'Expected one supported action: {clause}')
        verb = candidates[0]
        predicate = verbs[verb.lower_ if verb.lower_ in verbs else verb.lemma_]
        words = [t.lower_ for t in doc[verb.i + 1:] if not t.is_punct]
        if predicate == 'place':
            destinations = [i for i, w in enumerate(words) if w in {'on', 'onto', 'in', 'into', 'inside'}]
            if len(destinations) != 1:
                raise ValueError('Specify one placement destination')
            i = destinations[0]
            predicate = 'on' if words[i] in {'on', 'onto'} else 'in'
            item_words = words[:i]
            if 'from' in item_words:
                j = item_words.index('from')
                source = resolve(item_words[j+1:], 'receptacle')
                item_words = item_words[:j]
            args = [resolve(item_words, 'item'), resolve(words[i+1:], 'surface' if predicate == 'on' else 'container')]
        else:
            if predicate not in predicates or len(predicates[predicate]) != 1:
                raise ValueError(f'Unsupported predicate: {predicate}')
            args = [resolve(words, predicates[predicate][0])]
        if predicate not in predicates or len(args) != len(predicates[predicate]):
            raise ValueError(f'Invalid predicate: {predicate}')
        for arg, expected in zip(args, predicates[predicate]):
            if not is_type(objects[arg], expected, parents):
                raise ValueError(f'Invalid type for {arg}')
        for arg in args:
            for kind in ('item', 'container', 'surface', 'receptacle', 'waypoint'):
                if is_type(objects[arg], kind, parents):
                    references[kind] = arg

        # Keep only the latest desired state for each affected object.
        if predicate in ('holding', 'on', 'in'):
            key = ('item-location', args[0])
        elif predicate in ('open', 'closed'):
            key = ('container-state', args[0])
        elif predicate == 'robot-at':
            key = ('robot-location',)
        else:
            key = (predicate, *args)
        goals[key] = (predicate, args)
    if not goals:
        raise ValueError('No supported instruction found')
    held = [args[0] for predicate, args in goals.values() if predicate == 'holding']
    if len(held) > 1:
        raise ValueError('The robot cannot hold multiple items at once')
    return '(and ' + ' '.join(
        f'({predicate} {" ".join(args)})' for predicate, args in goals.values()) + ')' 


def prompt_for_goal(domain_file, problem_file):
    import tkinter as tk
    from tkinter import simpledialog, messagebox

    root = tk.Tk()
    root.withdraw()
    try:
        while True:
            instruction = simpledialog.askstring(
                "Stretch Robot - Task Input",
                "What would you like the robot to do?",
                parent=root
            )
            if instruction is None:
                return None
            try:
                return generate_goal(instruction, domain_file, problem_file)
            except ValueError as exc:
                messagebox.showerror("Invalid command", str(exc), parent=root)
    finally:
        root.destroy()


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('instruction', nargs='?')
    parser.add_argument('domain_file', nargs='?', default='domain.pddl')
    parser.add_argument('problem_file', nargs='?', default='problem.pddl')
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--domain', dest='domain_override')
    parser.add_argument('--problem', dest='problem_override')
    parser.add_argument('--use-xml', action='store_true',
                        help='Generate a test inventory from MuJoCo XML')
    parser.add_argument('--xml-file', default=str(Path.home() /
                        'ament_ws/src/cs685_fall26_materials/casas/large_house/large_house.xml'),
                        help='MuJoCo environment XML path')
    args = parser.parse_args()
    domain = args.domain_override or args.domain_file
    problem = args.problem_override or args.problem_file
    try:
        if args.use_xml:
            import sys
            from xml_to_pddl import extract_objects, generate_test_problem
            objects = extract_objects(args.xml_file)
            problem = generate_test_problem(objects)
            print(f'XML testing mode: {len(objects)} objects in {problem}', file=sys.stderr)
        if args.gui or args.instruction is None:
            goal = prompt_for_goal(domain, problem)
        else:
            goal = generate_goal(args.instruction, domain, problem)
        if goal is not None:
            print(goal)
    except (ValueError, OSError) as exc:
        parser.exit(1, f'{exc}\n')
