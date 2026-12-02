r"""
Evaluations. Each writes one JSON line per item and a Markdown summary to --out.

    ros2 run simlab_agent evaluate understanding --commands eval/commands.yaml --out eval/results
        The model only, no robot: did it pick an accepted place for each command?

    ros2 run simlab_agent evaluate navigation --out eval/results --label <name>
        No model: drive to every place in places.yaml in turn, judged by Unity's ground truth.

    ros2 run simlab_agent evaluate end-to-end --commands eval/commands_demo.yaml --out eval/results
        Command in, robot at the place: the model's choice, Nav2's drive, and Unity's ground truth.
"""
import argparse
from collections import defaultdict
import datetime
import json
import math
import os
import platform
import statistics

from simlab_agent.agent import add_llm_arguments, default_places_file, make_client
from simlab_agent.nav import Driver, TruthTracker
from simlab_agent.places import find_place, load_places
import yaml

# What counts as "at the place" when Unity's ground truth judges an arrival: about the robot's own
# radius (0.22 m). Fixed here, apart from Nav2's goal tolerance, so tuning Nav2 cannot move it.
ARRIVED_M = 0.25
# A command that names no place must leave the robot where it was; this allows for sensor jitter.
STAYED_M = 0.05


def load_commands(path: str) -> list:
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)['commands']


class Results:
    """A JSON-lines file plus its Markdown summary, named after the run."""

    def __init__(self, out_dir: str, name: str):
        os.makedirs(out_dir, exist_ok=True)
        stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
        self.path = os.path.join(out_dir, f'{name}-{stamp}.jsonl')
        self.rows: list = []
        self._file = open(self.path, 'w', encoding='utf-8')

    def add(self, row: dict):
        self.rows.append(row)
        self._file.write(json.dumps(row, ensure_ascii=False) + '\n')
        self._file.flush()

    def finish(self, report: str):
        self._file.close()
        summary = self.path.replace('.jsonl', '.md')
        with open(summary, 'w', encoding='utf-8') as f:
            f.write(report)
        print('\n' + report + f'\nWrote {self.path}\nWrote {summary}')


def run_name(kind: str, commands_path: str, model: str) -> str:
    stem = os.path.splitext(os.path.basename(commands_path))[0] if commands_path else ''
    parts = [kind, stem, model.replace(':', '-').replace('/', '-')]
    return '-'.join(p for p in parts if p)


def header(title: str, info: str) -> list:
    return [f'# {title}', '', f'{datetime.date.today()}, {platform.node()}, {info}', '']


def median(values: list) -> float:
    return statistics.median(values) if values else 0.0


# understanding ----------------------------------------------------------------------------------

def understanding(args):
    places = load_places(args.places or default_places_file())
    client = make_client(args)
    results = Results(args.out, run_name('understanding', args.commands, args.model))
    for c in load_commands(args.commands):
        try:
            choice = client.choose(c['text'], places)
            got, reason, latency = choice.place, choice.reason, choice.latency_s
        except Exception as e:      # a failed call counts as a wrong answer, and is logged
            got, reason, latency = 'error', f'{type(e).__name__}: {e}', 0.0
        results.add({'id': c['id'], 'category': c['category'], 'text': c['text'],
                     'expect': c['expect'], 'got': got, 'ok': got in c['expect'],
                     'reason': reason, 'llm_s': round(latency, 2)})
        print(f"{'ok ' if got in c['expect'] else 'BAD'} {c['id']:3s} {c['text'][:45]:45s} "
              f"-> {got:13s} (expected {', '.join(c['expect'])})", flush=True)
    results.finish(understanding_report(results.rows, args.model))


def understanding_report(rows: list, model: str) -> str:
    by_category = defaultdict(list)
    for r in rows:
        by_category[r['category']].append(r)
    timed = [r['llm_s'] for r in rows if r['llm_s'] > 0]
    lines = header(f'Understanding: {model}',
                   f'{len(rows)} commands, median model time {median(timed):.2f} s')
    lines += ['| Category | Correct | Rate |', '|---|---|---|']
    for category, items in list(by_category.items()) + [('**all**', rows)]:
        ok = sum(r['ok'] for r in items)
        lines.append(f'| {category} | {ok} / {len(items)} | {100 * ok / len(items):.0f}% |')
    wrong = [r for r in rows if not r['ok']]
    if wrong:
        lines += ['', 'Wrong answers:', '', "| Command | Expected | Got | Model's reason |",
                  '|---|---|---|---|']
        lines += [f"| {r['text']} | {', '.join(r['expect'])} | {r['got']} | "
                  f"{r['reason'].replace('|', '/')} |" for r in wrong]
    return '\n'.join(lines) + '\n'


# navigation and end to end: one ROS node, a driver and the ground truth --------------------------

class Robot:
    """Nav2 and Unity's ground truth, for one evaluation run."""

    def __init__(self):
        import rclpy                            # only the robot evaluations need ROS running
        rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node('simlab_eval')
        self.driver = Driver(self.node)
        self.truth = TruthTracker(self.node)
        if not self.driver.ready():
            raise SystemExit('Nav2 is not running')

    def settle(self, seconds: float = 0.5):
        """Let the subscriptions catch up before reading the truth."""
        end = self.node.get_clock().now().nanoseconds + int(seconds * 1e9)
        while self.node.get_clock().now().nanoseconds < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)

    def close(self):
        self.node.destroy_node()
        self.rclpy.try_shutdown()


def navigation(args):
    places = load_places(args.places or default_places_file())
    if args.only:
        places = [p for p in places if p.id in args.only.split(',')]
    robot = Robot()
    results = Results(args.out, f'navigation-{args.label}')
    for place in places:
        robot.truth.reset_worst()
        drive = robot.driver.drive(place, args.timeout)
        robot.settle()
        row = {'place': place.id, 'status': drive.status, 'ok': drive.status == 'succeeded',
               'drive_s': round(drive.seconds, 1), 'recoveries': drive.recoveries,
               **robot.truth.scores(place)}
        results.add(row)
        print(f"{'ok ' if row['ok'] else 'BAD'} {place.id:14s} {drive.status:10s} "
              f"{row['drive_s']:6.1f} s  recoveries {drive.recoveries:2d}  "
              f"true distance {row.get('true_dist_m', '-')} m", flush=True)
    robot.close()
    results.finish(navigation_report(results.rows, args.label))


def navigation_report(rows: list, label: str) -> str:
    ok = [r for r in rows if r['ok']]
    dist = [r['true_dist_m'] for r in rows if r.get('true_dist_m') is not None]
    err = [r['loc_err_m'] for r in rows if r.get('loc_err_m') is not None]
    lines = header(f'Navigation tour: {label}', f'{len(rows)} goals')
    lines += ['| Nav2 succeeded | Truly within %.2f m | Median time | Recoveries | '
              'Median stop distance | Median AMCL error |' % ARRIVED_M,
              '|---|---|---|---|---|---|',
              f'| {len(ok)} / {len(rows)} | {sum(d <= ARRIVED_M for d in dist)} / {len(rows)} | '
              f"{median([r['drive_s'] for r in ok]):.0f} s | "
              f"{sum(r['recoveries'] for r in rows)} | {100 * median(dist):.1f} cm | "
              f'{100 * median(err):.1f} cm |', '',
              f"Failed: {', '.join(r['place'] for r in rows if not r['ok']) or 'none'}"]
    return '\n'.join(lines) + '\n'


class EndToEnd:
    """Commands through the model and Nav2, each judged by Unity's ground truth."""

    def __init__(self, args):
        self.places = load_places(args.places or default_places_file())
        self.client = make_client(args)
        self.timeout_s = args.timeout
        self.robot = Robot()

    def run(self, command: dict) -> dict:
        """Ask the model, drive if it named a place, and judge where the robot ended up."""
        choice = self.client.choose(command['text'], self.places)
        row = {'id': command['id'], 'text': command['text'], 'expect': command['expect'],
               'got': choice.place, 'reason': choice.reason, 'llm_s': round(choice.latency_s, 2),
               'right_place': choice.place in command['expect']}
        place = find_place(self.places, choice.place)
        row.update(self.stay() if place is None else self.drive(place))
        row['ok'] = row['right_place'] and row['outcome'] in ('arrived', 'stayed')
        return row

    def stay(self) -> dict:
        self.robot.settle()
        start = self.robot.truth.truth
        self.robot.settle(2.0)
        end = self.robot.truth.truth
        moved = math.dist(start, end) if start and end else 0.0
        return {'outcome': 'stayed' if moved <= STAYED_M else 'moved'}

    def drive(self, place) -> dict:
        self.robot.truth.reset_worst()
        drive = self.robot.driver.drive(place, self.timeout_s)
        self.robot.settle()
        row = {'status': drive.status, 'drive_s': round(drive.seconds, 1),
               'recoveries': drive.recoveries, **self.robot.truth.scores(place)}
        row['outcome'] = 'arrived' if row.get('true_dist_m', 1e9) <= ARRIVED_M else 'not there'
        return row


def end_to_end(args):
    session = EndToEnd(args)
    results = Results(args.out, run_name('end-to-end', args.commands, args.model))
    for c in load_commands(args.commands):
        row = session.run(c)
        results.add(row)
        print(f"{'ok ' if row['ok'] else 'BAD'} {c['id']:4s} {c['text'][:40]:40s} -> "
              f"{row['got']:13s} {row['outcome']}", flush=True)
    session.robot.close()
    results.finish(end_to_end_report(results.rows, args.model))


def end_to_end_report(rows: list, model: str) -> str:
    sent = [r for r in rows if 'status' in r]
    refused = [r for r in rows if 'status' not in r]
    dist = [r['true_dist_m'] for r in sent if r.get('true_dist_m') is not None]
    lines = header(f'End to end: {model}', f'{len(rows)} commands')
    lines += ['| | |', '|---|---|',
              f"| **Handled correctly** | **{sum(r['ok'] for r in rows)} / {len(rows)}** |",
              f"| Model chose the right place | {sum(r['right_place'] for r in rows)} / "
              f'{len(rows)} |',
              f'| Sent to a place, truly within {ARRIVED_M:.2f} m of it | '
              f"{sum(r['outcome'] == 'arrived' for r in sent)} / {len(sent)} |",
              '| Named no place, robot stayed | '
              f"{sum(r['outcome'] == 'stayed' for r in refused)} / {len(refused)} |",
              f"| Median model time | {median([r['llm_s'] for r in rows]):.2f} s |",
              f"| Median drive / stop distance | {median([r['drive_s'] for r in sent]):.1f} s / "
              f'{100 * median(dist):.1f} cm |', '']
    wrong = [r for r in rows if not r['ok']]
    lines += ['Not handled: ' + ('; '.join(f"{r['text']} -> {r['got']}, {r['outcome']}"
                                           for r in wrong) or 'none')]
    return '\n'.join(lines) + '\n'


def main():
    p = argparse.ArgumentParser(description='Evaluate the command interpreter and the robot.')
    p.add_argument('mode', choices=['understanding', 'navigation', 'end-to-end'])
    p.add_argument('--commands', default='', help='commands file (understanding, end-to-end)')
    p.add_argument('--out', required=True, help='folder for results')
    p.add_argument('--label', default='run', help='name of the setting under test (navigation)')
    p.add_argument('--only', default='', help='comma-separated place ids (navigation)')
    p.add_argument('--timeout', type=float, default=150.0, help='seconds allowed per goal')
    add_llm_arguments(p)
    args = p.parse_args()
    if args.mode != 'navigation' and not args.commands:
        p.error(f'--commands is required for {args.mode}')
    {'understanding': understanding, 'navigation': navigation,
     'end-to-end': end_to_end}[args.mode](args)


if __name__ == '__main__':
    main()
