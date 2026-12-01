r"""
Evaluate the command interpreter against eval/commands.yaml.

    ros2 run simlab_agent evaluate understanding \\
        --commands <repo>/eval/commands.yaml --out <repo>/eval/results

"understanding" only asks the LLM (no robot): did it pick an accepted place for each command?
It writes one JSON line per command and a Markdown table per category, so models can be compared.

    ros2 run simlab_agent evaluate navigation --out <repo>/eval/results --label circle

"navigation" skips the LLM: it drives to every place in places.yaml in turn (a tour) and records
Nav2's result, the time and the number of recoveries, to compare navigation settings.
"""
import argparse
from collections import defaultdict
import datetime
import json
import os
import platform

from simlab_agent.agent import default_places_file, make_client
from simlab_agent.places import load_places
import yaml


def load_commands(path: str) -> list:
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)['commands']


def understanding(args) -> str:
    places = load_places(args.places or default_places_file())
    client = make_client(args)
    commands = load_commands(args.commands)
    stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    tag = args.model.replace(':', '-').replace('/', '-')
    os.makedirs(args.out, exist_ok=True)
    jsonl = os.path.join(args.out, f'understanding-{tag}-{stamp}.jsonl')

    rows = []
    with open(jsonl, 'w', encoding='utf-8') as out:
        for c in commands:
            try:
                choice = client.choose(c['text'], places)
                got, reason, latency = choice.place, choice.reason, choice.latency_s
            except Exception as e:      # a failed call counts as a wrong answer, and is logged
                got, reason, latency = 'error', f'{type(e).__name__}: {e}', 0.0
            row = {'id': c['id'], 'category': c['category'], 'text': c['text'],
                   'expect': c['expect'], 'got': got, 'ok': got in c['expect'],
                   'reason': reason, 'llm_s': round(latency, 2)}
            rows.append(row)
            out.write(json.dumps(row, ensure_ascii=False) + '\n')
            mark = 'ok ' if row['ok'] else 'BAD'
            print(f"{mark} {c['id']:3s} {c['text'][:45]:45s} -> {got:13s} "
                  f"(expected {', '.join(c['expect'])})", flush=True)

    report = markdown_report(rows, args.model)
    md = jsonl.replace('.jsonl', '.md')
    with open(md, 'w', encoding='utf-8') as f:
        f.write(report)
    print('\n' + report)
    print(f'Wrote {jsonl}\nWrote {md}')
    return md


def markdown_report(rows: list, model: str) -> str:
    by_cat = defaultdict(list)
    for r in rows:
        by_cat[r['category']].append(r)
    timed = [r['llm_s'] for r in rows if r['llm_s'] > 0]
    lines = [f'# Understanding: {model}', '',
             f'{datetime.date.today()}, {platform.node()}, {len(rows)} commands, '
             f'median LLM time {sorted(timed)[len(timed) // 2] if timed else 0:.2f} s', '',
             '| Category | Correct | Rate |', '|---|---|---|']
    for cat, items in by_cat.items():
        ok = sum(r['ok'] for r in items)
        lines.append(f'| {cat} | {ok} / {len(items)} | {100 * ok / len(items):.0f}% |')
    ok = sum(r['ok'] for r in rows)
    lines.append(f'| **all** | **{ok} / {len(rows)}** | **{100 * ok / len(rows):.0f}%** |')
    wrong = [r for r in rows if not r['ok']]
    if wrong:
        lines += ['', 'Wrong answers:', '', "| Command | Expected | Got | Model's reason |",
                  '|---|---|---|---|']
        for r in wrong:
            lines.append(f"| {r['text']} | {', '.join(r['expect'])} | {r['got']} | "
                         f"{r['reason'].replace('|', '/')} |")
    return '\n'.join(lines) + '\n'


def navigation(args) -> str:
    import math
    import time

    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
    from nav2_msgs.action import NavigateToPose
    import rclpy
    from rclpy.action import ActionClient

    names = {GoalStatus.STATUS_SUCCEEDED: 'succeeded', GoalStatus.STATUS_ABORTED: 'aborted',
             GoalStatus.STATUS_CANCELED: 'canceled'}
    places = load_places(args.places or default_places_file())
    if args.only:
        places = [p for p in places if p.id in args.only.split(',')]
    stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    os.makedirs(args.out, exist_ok=True)
    jsonl = os.path.join(args.out, f'navigation-{args.label}-{stamp}.jsonl')

    rclpy.init()
    node = rclpy.create_node('simlab_nav_eval')
    nav = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    if not nav.wait_for_server(timeout_sec=20.0):
        raise SystemExit('Nav2 is not running')

    # Where the robot really is (Unity, ground truth) and where it thinks it is (AMCL).
    pose: dict = {'truth': None, 'amcl': None, 'worst': 0.0}

    def localization_error():
        if pose['truth'] is None or pose['amcl'] is None:
            return None
        return math.dist(pose['truth'], pose['amcl'])

    def on_truth(msg):
        pose['truth'] = (msg.pose.position.x, msg.pose.position.y)
        err = localization_error()
        if err is not None:
            pose['worst'] = max(pose['worst'], err)

    def on_amcl(msg):
        pose['amcl'] = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    node.create_subscription(PoseStamped, 'ground_truth/pose', on_truth, 10)
    node.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', on_amcl, 10)
    rows = []
    with open(jsonl, 'w', encoding='utf-8') as out:
        for p in places:
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = node.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = p.x, p.y
            goal.pose.pose.orientation.z = math.sin(p.yaw / 2)
            goal.pose.pose.orientation.w = math.cos(p.yaw / 2)
            recoveries = [0]

            def on_feedback(fb, r=recoveries):
                r[0] = max(r[0], fb.feedback.number_of_recoveries)

            pose['worst'] = localization_error() or 0.0
            t0 = time.monotonic()
            sent = nav.send_goal_async(goal, feedback_callback=on_feedback)
            rclpy.spin_until_future_complete(node, sent, timeout_sec=10.0)
            handle = sent.result()
            status = 'rejected'
            if handle is not None and handle.accepted:
                done = handle.get_result_async()
                rclpy.spin_until_future_complete(node, done, timeout_sec=args.timeout)
                result = done.result() if done.done() else None
                if result is not None:
                    status = names.get(result.status, str(result.status))
                else:
                    cancel = handle.cancel_goal_async()
                    rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
                    status = 'timeout'
            row = {'place': p.id, 'status': status, 'ok': status == 'succeeded',
                   'drive_s': round(time.monotonic() - t0, 1), 'recoveries': recoveries[0]}
            if pose['truth'] is not None:
                err = localization_error()
                row['true_dist_m'] = round(math.dist(pose['truth'], (p.x, p.y)), 3)
                row['loc_err_m'] = round(err, 3) if err is not None else None
                row['loc_err_max_m'] = round(pose['worst'], 3)
            rows.append(row)
            out.write(json.dumps(row) + '\n')
            print(f"{'ok ' if row['ok'] else 'BAD'} {p.id:14s} {status:10s} "
                  f"{row['drive_s']:6.1f} s  recoveries {row['recoveries']:2d}  "
                  f"true distance {row.get('true_dist_m', '-')} m  AMCL error "
                  f"{row.get('loc_err_m', '-')} m (max {row.get('loc_err_max_m', '-')})",
                  flush=True)
    node.destroy_node()
    rclpy.try_shutdown()

    ok = [r for r in rows if r['ok']]
    times = sorted(r['drive_s'] for r in ok)
    errs = [r['loc_err_max_m'] for r in rows if r.get('loc_err_max_m') is not None]
    near = sum(1 for r in rows if r.get('true_dist_m') is not None and r['true_dist_m'] <= 0.25)
    report = (f'# Navigation tour: {args.label}\n\n{datetime.date.today()}, {len(rows)} goals\n\n'
              '| Nav2 succeeded | Really within 0.25 m | Median time | Recoveries '
              '| Worst AMCL error |\n|---|---|---|---|---|\n'
              f"| {len(ok)} / {len(rows)} | {f'{near} / {len(rows)}' if errs else '-'} | "
              f'{times[len(times) // 2] if times else 0:.0f} s | '
              f"{sum(r['recoveries'] for r in rows)} | "
              f"{f'{max(errs):.2f} m' if errs else '-'} |\n\n"
              f"Failed: {', '.join(r['place'] for r in rows if not r['ok']) or 'none'}\n")
    md = jsonl.replace('.jsonl', '.md')
    with open(md, 'w', encoding='utf-8') as f:
        f.write(report)
    print('\n' + report)
    return md


def main():
    p = argparse.ArgumentParser(description='Evaluate the command interpreter.')
    p.add_argument('mode', choices=['understanding', 'navigation'])
    p.add_argument('--commands', default='', help='eval/commands.yaml (understanding)')
    p.add_argument('--label', default='run', help='name of the setting under test (navigation)')
    p.add_argument('--only', default='', help='comma-separated place ids (navigation)')
    p.add_argument('--timeout', type=float, default=150.0, help='seconds per goal (navigation)')
    p.add_argument('--out', required=True, help='folder for results')
    p.add_argument('--places', default='')
    p.add_argument('--backend', choices=['ollama', 'openai'], default='ollama')
    p.add_argument('--model', default='qwen3.5:4b')
    p.add_argument('--url', default='')
    p.add_argument('--base-url', default='')
    p.add_argument('--api-key-env', default='LLM_API_KEY')
    args = p.parse_args()
    if args.mode == 'navigation':
        navigation(args)
    else:
        if not args.commands:
            p.error('--commands is required for understanding')
        understanding(args)


if __name__ == '__main__':
    main()
