"""
Compare a rerun of Ken's diagnostics (a worktree whose results/diag was regenerated) with the files committed here.

    python experiments/ken_diagnostics/compare_rerun.py --rerun <worktree>     (needs only the standard library)

Reports, per experiment: files present, identical scenarios, per-sample flag agreement, and group counts.
"""
import argparse
import collections
import glob
import json
import os
import re

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
DIAG = 'experiments/blocked/results/diag'


def load(root, sub):
    return {os.path.basename(f)[:-5]: json.load(open(f)) for f in glob.glob(os.path.join(root, DIAG, sub, '*.json'))}


def budget(root_new):
    for exp in ('e0', 'e1', 'e1r'):
        old, new = load(REPO, f'budget/{exp}/rows'), load(root_new, f'budget/{exp}/rows')
        same_scen = sum(all(old[k][f] == new[k][f] for f in ('A', 'G', 'b', 'total', 'extra')) for k in new)
        flags = [(a[f], b[f]) for k in new for a, b in zip(old[k]['samples'], new[k]['samples'])
                 for f in ('intact', 'valid', 'via_b')]
        exact = sum(a == b for k in new for a, b in zip(old[k]['samples'], new[k]['samples']))
        n = sum(r['n'] for r in new.values())
        print(f'{exp}: {len(new)}/{len(old)} scenarios, definition identical {same_scen}; flags equal '
              f'{sum(a == b for a, b in flags)}/{len(flags)}; samples equal in every field {exact}/{n}')
        tab = collections.defaultdict(lambda: collections.Counter())
        for k in new:
            for tag, d in (('published', old), ('rerun', new)):
                c = tab[new[k]['group']]
                c[f'{tag} n'] += d[k]['n']
                for f in ('valid', 'intact', 'via_b'):
                    c[f'{tag} {f}'] += d[k][f'n_{f}']
        for g, c in sorted(tab.items()):
            print(f'   {g:8s}', ' | '.join(f"{f} {c[f'published {f}']} -> {c[f'rerun {f}']}" for f in ('valid', 'intact', 'via_b')),
                  f"(of {c['rerun n']})")


def corridor(root_new):
    for mode in ('trace', 'noise', 'init'):
        old, new = load(REPO, f'corridor/{mode}'), load(root_new, f'corridor/{mode}')
        key = {'trace': 'final_via_b', 'noise': 'via_b', 'init': 'init'}[mode]
        print(f'{mode}: {len(new)}/{len(old)} scenarios; {key} identical in {sum(old[k][key] == new[k][key] for k in new)}')


def decisions(root_new):
    for f in ('budget/summary.md', 'budget/e2/summary.md', 'corridor/summary.md', 'budget/closed_loop.md'):
        p = os.path.join(root_new, DIAG, f)
        if not os.path.exists(p):
            print(f, 'missing in rerun')
            continue
        a, b = (open(os.path.join(r, DIAG, f), encoding='utf-8').read() for r in (REPO, root_new))
        print(f, 'text identical' if a == b else 'text DIFFERS')
        pick = lambda t: re.findall(r'^.*(?:decision:|verdict:|rho|W - Q|Agreement|Lock step|\| detour|\| through b).*$', t, re.M)
        for x, y in zip(pick(a), pick(b)):
            print('  ', 'same' if x == y else 'DIFF', '|', x if x == y else f'{x}\n        -> {y}')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--rerun', required=True)
    root = ap.parse_args().rerun
    budget(root)
    corridor(root)
    decisions(root)
