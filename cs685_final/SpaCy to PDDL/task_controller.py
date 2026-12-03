import argparse
import re
import sys
from pathlib import Path

from spacy_to_pddl import generate_goal, prompt_for_goal

BASE_DIR = Path(__file__).resolve().parent
DOMAIN_FILE = BASE_DIR / 'domain.pddl'
PROBLEM_FILE = BASE_DIR / 'problem.pddl'
GENERATED_FILE = BASE_DIR / 'problem_generated.pddl'


def build_problem(goal):
    problem = PROBLEM_FILE.read_text(encoding='utf-8')
    problem = re.sub(r';[^\n]*', '', problem)
    match = re.search(r'\(:goal\b', problem, re.IGNORECASE)
    if match is None:
        raise ValueError('No goal section found')

    start = match.start()
    depth = 0
    for i in range(start, len(problem)):
        if problem[i] == '(':
            depth += 1
        elif problem[i] == ')':
            depth -= 1
            if depth == 0:
                end = i + 1
                break
    else:
        raise ValueError('Invalid goal section')

    problem = problem[:start] + f'(:goal {goal})' + problem[end:]
    GENERATED_FILE.write_text(problem, encoding='utf-8')
    return GENERATED_FILE


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cli', action='store_true',
                        help='Use terminal input instead of the popup')
    parser.add_argument('--use-xml', action='store_true',
                        help='Use XML inventory for translation testing only')
    parser.add_argument('--xml-file', type=Path,
                        default=BASE_DIR / 'large_house.xml',
                        help='MuJoCo environment XML path')
    args = parser.parse_args()

    try:
        problem = PROBLEM_FILE
        if args.use_xml:
            from xml_to_pddl import extract_objects, generate_test_problem
            objects = extract_objects(args.xml_file)
            problem = generate_test_problem(objects, BASE_DIR / 'problem_test.pddl')
            print(f'XML testing mode: {len(objects)} objects in {problem}')

        if args.cli:
            instruction = input('What would you like the robot to do? ')
            goal = generate_goal(instruction, DOMAIN_FILE, problem)
        else:
            goal = prompt_for_goal(DOMAIN_FILE, problem)

        if goal is None:
            print('Task cancelled.')
            return 0

        print(f'\nGenerated goal: {goal}')
        if args.use_xml:
            print('XML inventory only: planning skipped (no initial world state).')
            return 0

        problem_file = build_problem(goal)
        print(f'Generated problem: {problem_file}')

        from planner import solve_pddl

        plan = solve_pddl(str(DOMAIN_FILE), str(problem_file))
        if plan is None:
            print('Unable to generate a plan.')
            return 1

        print('\nActions ready for execution:')
        for action in plan.actions:
            print(action)
        return 0

    except (ValueError, OSError, ImportError) as error:
        print(f'Error: {error}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
