from collections import deque
from dataclasses import dataclass
from itertools import product
import re


class PDDLError(Exception):
    """Malformed or inconsistent PDDL."""


class UnsupportedPDDLError(PDDLError):
    """Valid PDDL that uses a construct outside the supported subset."""


class PlanningError(Exception):
    """No plan reaches the goal."""


SUPPORTED_REQUIREMENTS = {":strips", ":typing"}
ROOT_TYPE = "object"


# ---------------------------------------------------------------- parsing

def tokenize(text):
    text = re.sub(r";[^\n]*", " ", text)
    return re.findall(r"[()]|[^\s()]+", text.lower())


def parse_sexpr(text):
    tokens = tokenize(text)
    if not tokens:
        raise PDDLError("Empty PDDL input.")
    stack = [[]]
    for token in tokens:
        if token == "(":
            stack.append([])
        elif token == ")":
            if len(stack) == 1:
                raise PDDLError("Unbalanced ')' in PDDL input.")
            closed = stack.pop()
            stack[-1].append(closed)
        else:
            stack[-1].append(token)
    if len(stack) != 1:
        raise PDDLError("Unbalanced '(' in PDDL input.")
    if len(stack[0]) != 1 or not isinstance(stack[0][0], list):
        raise PDDLError("Expected exactly one top-level (define ...) form.")
    return stack[0][0]


def parse_typed_list(items, what):
    """Return [(name, type)] from 'a b - t c - u d' (untyped -> object)."""
    result, pending = [], []
    index = 0
    while index < len(items):
        item = items[index]
        if isinstance(item, list):
            raise UnsupportedPDDLError(
                f"Unsupported type expression in {what}: {to_text(item)}"
            )
        if item == "-":
            if index + 1 >= len(items) or isinstance(items[index + 1], list):
                raise UnsupportedPDDLError(
                    f"Missing or unsupported type after '-' in {what} "
                    "(only single type names are supported, not 'either')."
                )
            if not pending:
                raise PDDLError(f"Type annotation without names in {what}.")
            result.extend((name, items[index + 1]) for name in pending)
            pending = []
            index += 2
            continue
        pending.append(item)
        index += 1
    result.extend((name, ROOT_TYPE) for name in pending)
    return result


def to_text(expr):
    if isinstance(expr, list):
        return "(" + " ".join(to_text(e) for e in expr) + ")"
    return expr


@dataclass(frozen=True)
class Action:
    name: str
    parameters: tuple       # ((var, type), ...)
    preconditions: tuple    # ((pred, arg...), ...) with vars
    add_effects: tuple
    del_effects: tuple


@dataclass(frozen=True)
class Domain:
    name: str
    types: dict             # type -> parent
    predicates: dict        # pred -> (type, ...)
    actions: dict           # name -> Action


@dataclass(frozen=True)
class Problem:
    name: str
    domain_name: str
    objects: dict           # object -> type
    init: frozenset
    goal: frozenset


@dataclass(frozen=True)
class GroundAction:
    name: str
    args: tuple
    preconditions: frozenset
    add_effects: frozenset
    del_effects: frozenset

    def __str__(self):
        return "(" + " ".join((self.name,) + self.args) + ")"


def _sections(define, kind):
    if not define or define[0] != "define":
        raise PDDLError(f"Expected (define ({kind} NAME) ...).")
    if len(define) < 2 or not isinstance(define[1], list) \
            or len(define[1]) != 2 or define[1][0] != kind:
        raise PDDLError(f"Expected ({kind} NAME) after define.")
    for section in define[2:]:
        if not isinstance(section, list) or not section \
                or not isinstance(section[0], str) \
                or not section[0].startswith(":"):
            raise PDDLError(f"Malformed section: {to_text(section)}")
    return define[1][1], define[2:]


def _conjunction(expr, where):
    """Flatten ATOM or (and ATOM...) to a list of items."""
    if expr == []:
        return []
    if isinstance(expr, list) and expr and expr[0] == "and":
        return expr[1:]
    return [expr]


def _check_atom(atom, predicates, where, variables=None):
    if not isinstance(atom, list) or not atom or isinstance(atom[0], list):
        raise PDDLError(f"Malformed atom in {where}: {to_text(atom)}")
    head = atom[0]
    if head in ("not", "or", "imply", "forall", "exists", "when", "="):
        raise UnsupportedPDDLError(
            f"'{head}' in {where} is outside the supported STRIPS subset: "
            f"{to_text(atom)}"
        )
    if head not in predicates:
        raise PDDLError(f"Undeclared predicate '{head}' in {where}.")
    if any(isinstance(arg, list) for arg in atom[1:]):
        raise UnsupportedPDDLError(
            f"Nested terms are not supported in {where}: {to_text(atom)}"
        )
    if len(atom) - 1 != len(predicates[head]):
        raise PDDLError(
            f"Predicate '{head}' expects {len(predicates[head])} "
            f"argument(s) in {where}: {to_text(atom)}"
        )
    for arg in atom[1:]:
        if variables is not None:
            if not arg.startswith("?"):
                raise UnsupportedPDDLError(
                    f"Constant '{arg}' in {where}; constants are not "
                    "supported in action schemas."
                )
            if arg not in variables:
                raise PDDLError(f"Unbound variable '{arg}' in {where}.")
        elif arg.startswith("?"):
            raise PDDLError(f"Variable '{arg}' in ground {where}.")
    return tuple(atom)


def is_subtype(types, child, parent):
    seen = set()
    while child not in seen:
        if child == parent:
            return True
        seen.add(child)
        child = types.get(child, ROOT_TYPE if child != ROOT_TYPE else child)
    return False


def parse_domain(text):
    name, sections = _sections(parse_sexpr(text), "domain")
    types = {ROOT_TYPE: ROOT_TYPE}
    predicates, actions = {}, {}
    for section in sections:
        key = section[0]
        if key == ":requirements":
            unsupported = set(section[1:]) - SUPPORTED_REQUIREMENTS
            if unsupported:
                raise UnsupportedPDDLError(
                    "Unsupported requirement(s): "
                    + ", ".join(sorted(unsupported))
                    + ". Supported: :strips, :typing."
                )
        elif key == ":types":
            for type_name, parent in parse_typed_list(section[1:], ":types"):
                types[type_name] = parent
        elif key == ":predicates":
            for decl in section[1:]:
                if not isinstance(decl, list) or not decl:
                    raise PDDLError(f"Malformed predicate: {to_text(decl)}")
                params = parse_typed_list(decl[1:], f"predicate {decl[0]}")
                predicates[decl[0]] = tuple(t for _, t in params)
        elif key == ":action":
            action = _parse_action(section, predicates)
            actions[action.name] = action
        else:
            raise UnsupportedPDDLError(
                f"Unsupported domain section '{key}'. Supported: "
                ":requirements, :types, :predicates, :action."
            )

    for type_name, parent in types.items():
        if parent not in types:
            raise PDDLError(f"Type '{type_name}' has undeclared parent "
                            f"'{parent}'.")
    for pred, arg_types in predicates.items():
        for arg_type in arg_types:
            if arg_type not in types:
                raise PDDLError(
                    f"Predicate '{pred}' uses undeclared type '{arg_type}'."
                )
    for action in actions.values():
        for var, var_type in action.parameters:
            if var_type not in types:
                raise PDDLError(f"Action '{action.name}' parameter {var} "
                                f"uses undeclared type '{var_type}'.")
        _check_action_types(action, predicates, types)
    if not actions:
        raise PDDLError("Domain declares no actions.")
    return Domain(name, types, predicates, actions)


def _parse_action(section, predicates):
    if len(section) < 2 or isinstance(section[1], list):
        raise PDDLError("Action without a name.")
    name = section[1]
    fields = {}
    rest = section[2:]
    if len(rest) % 2:
        raise PDDLError(f"Action '{name}' has an odd number of fields.")
    for key, value in zip(rest[::2], rest[1::2]):
        if key not in (":parameters", ":precondition", ":effect"):
            raise UnsupportedPDDLError(
                f"Unsupported action field '{key}' in '{name}'."
            )
        fields[key] = value

    parameters = tuple(parse_typed_list(fields.get(":parameters", []),
                                        f"action {name} parameters"))
    variables = {var for var, _ in parameters}
    if any(not var.startswith("?") for var in variables):
        raise PDDLError(f"Action '{name}' parameters must start with '?'.")

    where = f"precondition of '{name}'"
    preconditions = tuple(
        _check_atom(atom, predicates, where, variables)
        for atom in _conjunction(fields.get(":precondition", []), where)
    )

    add, delete = [], []
    where = f"effect of '{name}'"
    for literal in _conjunction(fields.get(":effect", []), where):
        if isinstance(literal, list) and literal and literal[0] == "not":
            if len(literal) != 2:
                raise PDDLError(f"Malformed (not ...) in {where}.")
            delete.append(_check_atom(literal[1], predicates, where,
                                      variables))
        else:
            add.append(_check_atom(literal, predicates, where, variables))
    return Action(name, parameters, preconditions, tuple(add), tuple(delete))


def _check_action_types(action, predicates, types):
    var_types = dict(action.parameters)
    for atom in action.preconditions + action.add_effects + action.del_effects:
        for arg, expected in zip(atom[1:], predicates[atom[0]]):
            if not is_subtype(types, var_types[arg], expected):
                raise PDDLError(
                    f"Action '{action.name}': {arg} of type "
                    f"'{var_types[arg]}' is not a '{expected}' in "
                    f"{to_text(list(atom))}."
                )


def parse_problem(text, domain):
    name, sections = _sections(parse_sexpr(text), "problem")
    domain_name, objects = None, {}
    init_atoms, goal_atoms = None, None
    for section in sections:
        key = section[0]
        if key == ":domain":
            domain_name = section[1] if len(section) == 2 else None
        elif key == ":objects":
            for obj, obj_type in parse_typed_list(section[1:], ":objects"):
                if obj_type not in domain.types:
                    raise PDDLError(
                        f"Object '{obj}' has undeclared type '{obj_type}'."
                    )
                objects[obj] = obj_type
        elif key == ":init":
            init_atoms = section[1:]
        elif key == ":goal":
            if len(section) != 2:
                raise PDDLError("(:goal ...) must contain one expression.")
            goal_atoms = _conjunction(section[1], ":goal")
        else:
            raise UnsupportedPDDLError(
                f"Unsupported problem section '{key}'. Supported: "
                ":domain, :objects, :init, :goal."
            )

    if domain_name != domain.name:
        raise PDDLError(f"Problem '{name}' is for domain '{domain_name}', "
                        f"not '{domain.name}'.")
    if init_atoms is None or goal_atoms is None:
        raise PDDLError(f"Problem '{name}' needs both :init and :goal.")

    def ground(atoms, where):
        result = set()
        for atom in atoms:
            atom = _check_atom(atom, domain.predicates, where)
            for arg, expected in zip(atom[1:], domain.predicates[atom[0]]):
                if arg not in objects:
                    raise PDDLError(f"Undeclared object '{arg}' in {where}.")
                if not is_subtype(domain.types, objects[arg], expected):
                    raise PDDLError(
                        f"Object '{arg}' is not a '{expected}' in {where}: "
                        f"{to_text(list(atom))}"
                    )
            result.add(atom)
        return frozenset(result)

    return Problem(name, domain_name, objects,
                   ground(init_atoms, ":init"), ground(goal_atoms, ":goal"))


# --------------------------------------------------------------- planning

def ground_actions(domain, problem):
    """Instantiate every action schema with every type-compatible object."""
    grounded = []
    for action in sorted(domain.actions.values(), key=lambda a: a.name):
        candidates = [
            sorted(obj for obj, obj_type in problem.objects.items()
                   if is_subtype(domain.types, obj_type, var_type))
            for _, var_type in action.parameters
        ]
        for values in product(*candidates):
            binding = dict(zip((v for v, _ in action.parameters), values))

            def bind(atoms):
                return frozenset(
                    (atom[0],) + tuple(binding[arg] for arg in atom[1:])
                    for atom in atoms
                )
            grounded.append(GroundAction(
                action.name, tuple(values), bind(action.preconditions),
                bind(action.add_effects), bind(action.del_effects),
            ))
    return grounded


def apply(state, action):
    """STRIPS successor: delete effects first, then add effects."""
    return (state - action.del_effects) | action.add_effects


def plan_bfs(domain, problem, max_states=100000):
    """Return a shortest list of GroundActions reaching the goal."""
    actions = ground_actions(domain, problem)
    start = problem.init
    if problem.goal <= start:
        return []
    parents = {start: None}
    frontier = deque([start])
    while frontier:
        state = frontier.popleft()
        for action in actions:
            if not action.preconditions <= state:
                continue
            successor = apply(state, action)
            if successor in parents:
                continue
            parents[successor] = (state, action)
            if problem.goal <= successor:
                plan = []
                while parents[successor] is not None:
                    successor, step = parents[successor]
                    plan.append(step)
                return plan[::-1]
            if len(parents) >= max_states:
                raise PlanningError(
                    f"Search limit of {max_states} states reached for "
                    f"problem '{problem.name}'."
                )
            frontier.append(successor)
    raise PlanningError(
        f"Goal of problem '{problem.name}' is unreachable: exhausted "
        f"{len(parents)} reachable state(s). Unsatisfied goal facts: "
        + ", ".join(format_atom(a) for a in sorted(problem.goal - start))
    )


def validate_plan(problem, plan):
    """Simulate the plan; raise PlanningError if a step or the goal fails."""
    state = problem.init
    for index, action in enumerate(plan, 1):
        missing = action.preconditions - state
        if missing:
            raise PlanningError(
                f"Step {index} {action} is not applicable; missing "
                + ", ".join(format_atom(a) for a in sorted(missing))
            )
        state = apply(state, action)
    if not problem.goal <= state:
        raise PlanningError("Plan does not reach the goal; missing "
                            + ", ".join(format_atom(a) for a in
                                        sorted(problem.goal - state)))
    return state


def format_atom(atom):
    return "(" + " ".join(atom) + ")"


def load_and_plan(domain_path, problem_path, max_states=100000):
    """Read both files, plan, validate, and return (domain, problem, plan)."""
    with open(domain_path, encoding="utf-8") as stream:
        domain = parse_domain(stream.read())
    with open(problem_path, encoding="utf-8") as stream:
        problem = parse_problem(stream.read(), domain)
    plan = plan_bfs(domain, problem, max_states)
    validate_plan(problem, plan)
    return domain, problem, plan
