r"""
Evaluate the command interpreter against eval/commands.yaml.

    ros2 run simlab_agent evaluate understanding \\
        --commands <repo>/eval/commands.yaml --out <repo>/eval/results

"understanding" only asks the LLM (no robot): did it pick an accepted place for each command?
It writes one JSON line per command and a Markdown table per category, so models can be compared.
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


def main():
    p = argparse.ArgumentParser(description='Evaluate the command interpreter.')
    p.add_argument('mode', choices=['understanding'])
    p.add_argument('--commands', required=True, help='eval/commands.yaml')
    p.add_argument('--out', required=True, help='folder for results')
    p.add_argument('--places', default='')
    p.add_argument('--backend', choices=['ollama', 'openai'], default='ollama')
    p.add_argument('--model', default='qwen3.5:4b')
    p.add_argument('--url', default='')
    p.add_argument('--base-url', default='')
    p.add_argument('--api-key-env', default='LLM_API_KEY')
    args = p.parse_args()
    understanding(args)


if __name__ == '__main__':
    main()
