"""Turn a symbolic STRIPS plan into physical waypoint goals (ROS-free).

The ROS node supplies two callables, so this module can be tested without
ROS or the simulator:

    navigate(waypoint) -> (succeeded: bool, message: str)
    locate() -> location name or None   # region containing the robot

Symbolic state only changes after every waypoint of an action has succeeded
and, for a move, after the robot is confirmed inside the destination region.
"""

from dataclasses import dataclass, field
import math

from cs685_planning.strips_planner import PlanningError, apply, format_atom


@dataclass(frozen=True)
class Waypoint:
    x: float
    y: float
    yaw: float      # radians

    def __str__(self):
        return (f"x={self.x:.2f} y={self.y:.2f} "
                f"yaw={math.degrees(self.yaw):.0f}deg")


@dataclass(frozen=True)
class Region:
    x_min: float
    x_max: float
    y_min: float
    y_max: float

    def contains(self, x, y, margin=0.0):
        return (self.x_min - margin <= x <= self.x_max + margin
                and self.y_min - margin <= y <= self.y_max + margin)


class TaskWaypoints:
    """Action-to-waypoint table and location regions from a YAML mapping."""

    def __init__(self, data):
        self.frame_id = data.get("frame_id", "map")
        self.regions = {
            name: Region(*map(float, spec["x"]), *map(float, spec["y"]))
            for name, spec in data["regions"].items()
        }
        self.actions = {
            " ".join(key.lower().split()): tuple(
                Waypoint(float(x), float(y), math.radians(float(yaw)))
                for x, y, yaw in points
            )
            for key, points in data["actions"].items()
        }

    @classmethod
    def from_file(cls, path):
        import yaml  # python3-yaml ships with ROS 2
        with open(path, encoding="utf-8") as stream:
            return cls(yaml.safe_load(stream))

    @staticmethod
    def key(action):
        return " ".join((action.name,) + action.args)

    def waypoints_for(self, action):
        return self.actions[self.key(action)]

    def check_plan(self, plan):
        """Raise PlanningError if any plan step has no physical mapping."""
        missing = [str(step) for step in plan
                   if self.key(step) not in self.actions
                   or not self.actions[self.key(step)]]
        if missing:
            raise PlanningError(
                "No waypoints configured for: " + ", ".join(missing)
            )

    def locate(self, x, y):
        """Return the first region containing (x, y), or None."""
        for name, region in self.regions.items():
            if region.contains(x, y):
                return name
        return None


def ground_robot_location(problem, location, predicate="at"):
    """Return a copy of problem whose (at ?) fact is the observed location."""
    if location not in problem.objects:
        raise PlanningError(f"Observed location '{location}' is not an "
                            f"object of problem '{problem.name}'.")
    init = frozenset(a for a in problem.init if a[0] != predicate)
    init |= {(predicate, location)}
    return type(problem)(problem.name, problem.domain_name, problem.objects,
                         init, problem.goal)


def describe_state(state, predicates=("at", "explored")):
    return " ".join(format_atom(a) for a in sorted(state)
                    if a[0] in predicates) or "(empty)"


@dataclass
class ExecutionResult:
    succeeded: bool
    message: str
    completed: list = field(default_factory=list)
    state: frozenset = frozenset()


class PlanExecutor:
    def __init__(self, problem, plan, waypoints, navigate, locate,
                 log=print, should_stop=lambda: False):
        self.problem = problem
        self.plan = plan
        self.waypoints = waypoints
        self.navigate = navigate
        self.locate = locate
        self.log = log
        self.should_stop = should_stop
        self.state = problem.init

    def run(self):
        completed = []
        total = len(self.plan)
        for index, step in enumerate(self.plan, 1):
            prefix = f"[step {index}/{total}] {step}"
            missing = step.preconditions - self.state
            if missing:
                return self._fail(
                    f"{prefix} is no longer applicable; missing "
                    + ", ".join(format_atom(a) for a in sorted(missing)),
                    completed)

            points = self.waypoints.waypoints_for(step)
            self.log(f"{prefix}: starting ({len(points)} waypoint(s))")
            for number, point in enumerate(points, 1):
                if self.should_stop():
                    return self._fail(f"{prefix} cancelled before waypoint "
                                      f"{number}/{len(points)}.", completed)
                self.log(f"{prefix}: waypoint {number}/{len(points)} {point}")
                succeeded, message = self.navigate(point)
                if not succeeded:
                    return self._fail(
                        f"{prefix} failed at waypoint {number}/{len(points)} "
                        f"({point}): {message}", completed)

            if step.name == "move":
                destination = step.args[-1]
                observed = self.locate()
                if observed != destination:
                    return self._fail(
                        f"{prefix} reached its waypoints but the robot is "
                        f"localized in '{observed}', not '{destination}'.",
                        completed)

            self.state = apply(self.state, step)
            completed.append(step)
            self.log(f"{prefix}: succeeded; state: "
                     f"{describe_state(self.state)}")

        if not self.problem.goal <= self.state:
            return self._fail("All steps finished but the goal is not "
                              "satisfied.", completed)
        return ExecutionResult(
            True, f"Plan complete: {len(completed)}/{total} action(s) "
                  f"succeeded; goal {describe_state(self.problem.goal)} "
                  "reached.", completed, self.state)

    def _fail(self, message, completed):
        return ExecutionResult(False, message, completed, self.state)
