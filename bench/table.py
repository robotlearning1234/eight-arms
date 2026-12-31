#!/usr/bin/env python3
"""Print the README table from results/; --write puts it into the README, --check compares."""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
START, END = '<!-- table -->', '<!-- /table -->'


def rows(name, which):
  return [json.loads(line) for line in open(ROOT / f'results/{name}/{which}.jsonl')]


def finish(name, which):
  """Mean finish. The search never gives the same plan twice, so where repeats exist all of them count, not the saved one."""
  file = ROOT / f'results/{name}_repeats.jsonl'
  every = [r for r in map(json.loads, open(file)) if r['set'] == which] if file.exists() else rows(name, which)
  by = {e: [r['makespan_s'] for r in every if r['episode'] == e] for e in {r['episode'] for r in every}}
  return {e: sum(t) / len(t) for e, t in by.items()}


def lines(folder):
  return sum(len(f.read_text().splitlines()) for f in (ROOT / folder).iterdir() if f.suffix in ('.py', '.cpp'))


def table():
  theirs = {r['episode']: r for r in map(json.loads, open(ROOT / 'results/cuarms_baseline.jsonl'))}
  out = ['| | lines | targets | mean finish | faster than cuArms | validation cells: targets | mean finish |',
         '|---|---:|---:|---:|---:|---:|---:|']
  for name, label in (('planner', '**planner**'), ('planner_short', '**planner_short**')):
    a, b = rows(name, 'cuarms'), rows(name, 'cells')
    ta, tb = finish(name, 'cuarms'), finish(name, 'cells')
    out.append(f"| {label} | {lines(name)} | {sum(r['solved'] for r in a)}/{sum(r['targets'] for r in a)} | "
               f"{sum(ta.values()) / len(ta):.2f} s | "
               f"{sum(t < theirs[e]['makespan_s'] for e, t in ta.items())} of {len(a)} | "
               f"{sum(r['solved'] for r in b)}/{sum(r['targets'] for r in b)} | "
               f"{sum(tb.values()) / len(tb):.2f} s |")
  t = list(theirs.values())
  out.append(f"| cuArms (NVIDIA, GPU) | library | {sum(r['solved'] for r in t)}/{40 * len(t)} | "
             f"{sum(r['makespan_s'] for r in t) / len(t):.2f} s | | not run | |")
  every = [r for n in ('planner', 'planner_short') for s in ('cuarms', 'cells', 'four') for r in rows(n, s)]
  touching = sum(r['collisions'] + r['fine_steps'] for r in every)
  out += ['', f'Contacts found in our {len(every)} saved plans: {touching}.']
  again = [json.loads(line) for n in ('planner', 'planner_short') for line in open(ROOT / f'results/{n}_repeats.jsonl')]
  bad = sum(r['collisions'] + r['fine_steps'] > 0 or not r['home'] or bool(r['error']) for r in again)
  out += ['', f"Finish times are robot motion only, without the planning before it. For our planners they are means of {len(again) // 50} runs "
          f'per episode, {len(again) // 2} runs of each planner; runs with a contact, an error or an arm not home: {bad}. '
          f"Longest planning time: {max(r['plan_s'] for r in again):.0f} s."]
  return '\n'.join(out)


def main():
  readme = ROOT / 'README.md'
  text, new = readme.read_text(), f'{START}\n{table()}\n{END}'
  if '--write' in sys.argv:
    a, b = (text.index('@@TABLE@@'),) * 2 if '@@TABLE@@' in text else (text.index(START), text.index(END))
    readme.write_text(text[:a] + new + text[b + len('@@TABLE@@' if '@@TABLE@@' in text else END):])
  elif '--check' in sys.argv:
    sys.exit(0 if new in text else 'README table differs from results/')
  else:
    print(table())


if __name__ == '__main__':
  main()
