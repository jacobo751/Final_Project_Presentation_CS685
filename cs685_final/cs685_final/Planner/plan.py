#!/usr/bin/env python3
"""Print the PDDL plan and its waypoints without starting ROS or MuJoCo.

    ros2 run cs685_nav plan.py                      # main problem
    ros2 run cs685_nav plan.py inspect_room2
    ros2 run cs685_nav plan.py path/to/problem.pddl --start room2
"""

import argparse
import sys

from cs685_planning import resolve_problem, resource_path
from cs685_planning.strips_planner import (
    PDDLError, PlanningError, load_and_plan, plan_bfs, validate_plan)
from cs685_planning.task_executor import (
    TaskWaypoints, describe_state, ground_robot_location)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("problem", nargs="?", default="explore_both_rooms",
                        help="problem name in share/cs685_nav/pddl, or a path")
    parser.add_argument("--domain", default=resource_path("pddl",
                                                          "domain.pddl"))
    parser.add_argument("--waypoints", default=resource_path(
        "config", "task_waypoints.yaml"))
    parser.add_argument("--start", help="override the problem's (at ?) fact, "
                        "as the ROS executor does from the robot's pose")
    parser.add_argument("--no-waypoints", action="store_true",
                        help="print only the symbolic plan")
    args = parser.parse_args()

    problem_path = resolve_problem(args.problem)
    try:
        domain, problem, plan = load_and_plan(args.domain, problem_path)
        if args.start:
            problem = ground_robot_location(problem, args.start)
            plan = plan_bfs(domain, problem)
            validate_plan(problem, plan)
        waypoints = None if args.no_waypoints else \
            TaskWaypoints.from_file(args.waypoints)
        if waypoints:
            waypoints.check_plan(plan)
    except (OSError, PDDLError, PlanningError) as error:
        print(f"ERROR ({type(error).__name__}): {error}", file=sys.stderr)
        return 1

    print(f"domain:  {domain.name} ({args.domain})")
    print(f"problem: {problem.name} ({problem_path})")
    print(f"init:    {describe_state(problem.init)}")
    print(f"goal:    {describe_state(problem.goal)}")
    print(f"plan:    {len(plan)} action(s)")
    for index, step in enumerate(plan, 1):
        print(f"  {index}. {step}")
        if waypoints:
            for point in waypoints.waypoints_for(step):
                print(f"       -> {point}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
