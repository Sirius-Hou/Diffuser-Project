"""
LaTeX number macros for the extension results (report/figures/numbers.tex), shared by the English and
Chinese reports. Run make_tables.py first (it writes tables.json); the early-rejection offline numbers come
from experiments/blocked/results/diag/early_reject/summary_mps_n256.json.

    python3 report/scripts/make_tables.py && python3 report/scripts/make_numbers.py
"""
import json
import os

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
T = json.load(open(os.path.join(REPO, 'report/figures/tables.json')))
ER = os.path.join(REPO, 'experiments/blocked/results/diag/early_reject/summary_mps_n256.json')
J = '32'


def p(x):
    return '<0.001' if x < 0.001 else f'{x:.3g}'


def main():
    m = {}
    lag = T['rows']['ours (corners) + lag']
    m['OLagLong'] = f"{lag['longer']['k']}/{lag['longer']['n']}"
    m['OLagCI'] = f"{lag['longer']['lo'] * 100:.0f}--{lag['longer']['hi'] * 100:.0f}"
    m['OLagSame'] = f"{lag['same']['k']}/{lag['same']['n']}"
    m['OLagHit'] = str(lag['longer']['hit'])
    m['OLagTime'] = '--'                    # run on another CPU: planning seconds not comparable with the VM
    m['OLagSteps'] = f"{lag['longer']['steps']:.0f}" if lag['longer']['steps'] else '--'
    for key, name in (('ours (corners) + lag vs ours (corners)', 'LagVsOurs'),
                      ('A*-line + lag vs ours (corners) + lag', 'LineVsLag'),
                      ('A*-line + lag vs ours (corners)', 'LineVsOurs')):
        d = T['pairs'][key]
        m[f'{name}N'], m[f'{name}A'], m[f'{name}B'], m[f'{name}P'] = str(d['n']), str(d['only_a']), str(d['only_b']), p(d['p'])
    names = dict(zip(['B1', 'B2', 'ours (junctions)', 'ours (corners)', 'ours (corners) + lag', 'A*-line + lag', 'oracle'],
                     ['LadA', 'LadB', 'LadC', 'LadD', 'LadE', 'LadF', 'LadG']))
    for k, name in names.items():
        d = T['ladder'][k]
        m[name] = f"+{d['gain']}/$-${d['loss']}"
        m[name + 'P'] = p(d['p'])
    cur = os.path.join(REPO, 'report/figures/er_curve.json')
    if os.path.exists(cur):
        c = json.load(open(cur))
        m['ERcurveFrac'] = f"{c['frac'] * 100:.0f}"
        m['ERcurvePsixteen'] = f"{c['p16']:.2f}"
    e = T['er_closed']
    m['ERcN'] = str(e['n'])
    m['ERcER'] = f"{e['er']['k']}/{e['n']}"
    m['ERcBT'] = f"{e['b2']['k']}/{e['n']}"
    m['ERcOnlyER'], m['ERcOnlyBT'], m['ERcP'] = str(e['only_er']), str(e['only_b2']), p(e['p'])
    m['ERcNfeER'], m['ERcNfeBT'] = f"{e['nfe_er_mean'] / 1000:.1f}", f"{e['nfe_b2_mean'] / 1000:.1f}"
    m['ERcHitER'], m['ERcHitBT'] = str(e['er']['hit']), str(e['b2']['hit'])
    m['ERcTimeER'], m['ERcTimeBT'] = f"{e['time_er_mean']:.0f}", f"{e['time_b2_mean']:.0f}"
    m['ERcNfeCut'] = f"{(1 - e['nfe_er_mean'] / e['nfe_b2_mean']) * 100:.0f}"
    m['ERcInN'], m['ERcInER'], m['ERcInBT'] = str(e['in']['n']), str(e['in']['er']), str(e['in']['b2'])
    m['ERcOutN'], m['ERcOutER'], m['ERcOutBT'] = str(e['out']['n']), str(e['out']['er']), str(e['out']['b2'])
    m['ERcFails'], m['ERcStuck'] = str(e['fails']), str(e['stuck'])
    m['BTvmLong'] = f"{T['rows']['B2']['longer']['k']}/{T['rows']['B2']['longer']['n']}"
    if os.path.exists(ER):
        s = json.load(open(ER))
        g = s['groups']
        for k, name in (('S-small', 'SS'), ('S-large', 'SL'), ('L-small', 'LS'), ('L-large', 'LL')):
            m[f'ERo{name}Base'] = f"{g[k][J]['p16_base']:.2f}"
            m[f'ERo{name}ER'] = f"{g[k][J]['p16_er']:.2f}"
            m[f'ERo{name}Better'] = str(g[k][J]['better'])
            m[f'ERo{name}Worse'] = str(g[k][J]['worse'])
            m[f'ERo{name}Rej'] = f"{g[k][J]['rejected'] * 100:.0f}"
            m[f'ERo{name}Kept'] = f"{g[k][J]['valid_kept']}/{g[k][J]['valid_base']}"
            m[f'ERo{name}Cost'] = f"{g[k][J]['cost']:.2f}"
            if g[k][J]['valid_base']:
                rho = g[k][J]['valid_kept'] / g[k][J]['valid_base']
                m[f'ERo{name}Rho'] = f"{rho:.2f}"
                m[f'ERo{name}Gain'] = f"{rho / g[k][J]['cost']:.1f}"
        m['EROscen'] = str(s['n_scenarios'])
        sk = [x for x in s['scenarios'].values()]
        m['EROallBetter'] = str(sum(x[J]['p16_er'] > x[J]['p16_base'] + 1e-9 for x in sk))
        m['EROallWorse'] = str(sum(x[J]['p16_er'] < x[J]['p16_base'] - 1e-9 for x in sk))
    cf = os.path.join(REPO, 'experiments/blocked/results/confirm/confirm.json')     # pre-registered, PREREGISTRATION_ext.md
    if os.path.exists(cf):
        G = json.load(open(cf))['groups']
        for key, name in (('pooled, within budget (route left <= 15)', 'CFin'), ('pooled, beyond budget (route left >= 16)', 'CFout'),
                          ('confirm, within budget (route left <= 15)', 'CFa'), ('confirm2, within budget (route left <= 15)', 'CFb')):
            g = G[key]
            m[name + 'N'], m[name + 'ER'], m[name + 'BT'] = str(g['n']), str(g['er']), str(g['b2'])
            m[name + 'OE'], m[name + 'OB'], m[name + 'P'] = str(g['only_er']), str(g['only_b2']), p(g['p'])
            m[name + 'PctER'], m[name + 'PctBT'] = f"{100 * g['er'] / g['n']:.0f}", f"{100 * g['b2'] / g['n']:.0f}"
            m[name + 'HitER'], m[name + 'HitBT'] = str(g['hit_er']), str(g['hit_b2'])
            m[name + 'NfeCut'] = f"{(1 - g['nfe_er'] / g['nfe_b2']) * 100:.0f}"
    out = os.path.join(REPO, 'report/figures/numbers.tex')
    with open(out, 'w') as f:
        f.write('% generated by report/scripts/make_numbers.py; do not edit\n')
        for k, v in m.items():
            f.write(f'\\newcommand{{\\{k}}}{{{v}}}\n')
    print(open(out).read())


if __name__ == '__main__':
    main()
