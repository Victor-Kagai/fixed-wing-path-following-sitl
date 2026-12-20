"""Score flights against the planned path and draw the figures.

Error is the distance from the simulator's TRUE position to the nearest point of the planned
fillet path, so estimation error in the EKF counts against the controller, as it would in flight.
Scoring starts once the aircraft has finished the first leg (initial capture excluded).

Run: python -m analysis.report runs/calm-guided runs/calm-auto ... --out docs
"""
import argparse
import csv
import json
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml

from guidance.paths import distance_to_path, fillet_path, sample_path, turn_radius

INK, MUTED, GRID = '#1f2328', '#6b7280', '#e5e7eb'
COLORS = {'guided': '#2563eb', 'auto': '#d97706'}
LABELS = {'guided': 'Vector-field guidance (this repo)', 'auto': 'ArduPlane L1 (AUTO mission)'}


def load(run):
    rows = list(csv.DictReader(open(os.path.join(run, 'log.csv'))))
    num = {k: np.array([float(r[k]) for r in rows]) for k in rows[0] if k != 'mode'}
    num['mode'] = [r['mode'] for r in rows]
    return num


def score(log, segs):
    g = log['guiding'] > 0
    started = g & ((log['seg'] > 0) | (log['lap'] > 0))
    idx = np.where(started)[0]
    p = np.column_stack((log['true_n'][idx], log['true_e'][idx]))
    d = np.array([distance_to_path(q, segs) for q in p])
    bank = np.degrees(np.abs(log['roll'][idx]))
    on_line = (log['seg'][idx] % 2) == 0          # segments alternate line, arc, line, ...
    return idx, d, {'rms_m': float(np.sqrt(np.mean(d ** 2))), 'legs_rms_m': float(np.sqrt(np.mean(d[on_line] ** 2))),
                    'p95_m': float(np.percentile(d, 95)),
                    'max_m': float(d.max()), 'max_bank_deg': float(bank.max()),
                    'duration_s': float(log['t'][idx[-1]] - log['t'][idx[0]])}


def style(ax):
    ax.grid(color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color(MUTED)
    ax.tick_params(colors=MUTED, labelsize=9)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('runs', nargs='+')
    ap.add_argument('--config', default='config/sitl_plane.yaml')
    ap.add_argument('--out', default='docs')
    ap.add_argument('--turn-radius', type=float, help='score against this fillet radius instead of the config')
    a = ap.parse_args()
    cfg = yaml.safe_load(open(a.config))
    wps = np.array(cfg['mission']['waypoints'], float)
    segs = fillet_path(wps, a.turn_radius or turn_radius(cfg))
    path = sample_path(segs)
    os.makedirs(a.out, exist_ok=True)

    results = {}
    for run in a.runs:
        name = os.path.basename(run.rstrip('/'))
        mode = 'guided' if name.endswith('guided') else 'auto'
        case = name.rsplit('-', 1)[0].removeprefix('v1-')
        log = load(run)
        idx, d, s = score(log, segs)
        results[name] = s
        results[name]['_'] = (case, mode, log, idx, d)

    cases = sorted({v['_'][0] for v in results.values()}, key=lambda c: ['calm', 'wind', 'gusty'].index(c)
                   if c in ['calm', 'wind', 'gusty'] else 9)
    for case in cases:
        fig, axes = plt.subplots(1, 2, figsize=(12, 5.2), gridspec_kw={'width_ratios': [1, 1.25]})
        ax = axes[0]
        style(ax)
        ax.plot(path[:, 1], path[:, 0], color=INK, lw=1.2, ls=(0, (4, 3)), label='Planned path')
        ax.scatter(wps[:, 1], wps[:, 0], s=22, color=INK, zorder=5, label='Waypoints')
        for mode in ('auto', 'guided'):
            key = next((k for k, v in results.items() if v['_'][:2] == (case, mode)), None)
            if key is None:
                continue
            _, _, log, idx, _ = results[key]['_']
            ax.plot(log['true_e'][idx], log['true_n'][idx], color=COLORS[mode], lw=2, label=LABELS[mode])
        ax.set_aspect('equal')
        ax.set_xlabel('East (m)', color=MUTED)
        ax.set_ylabel('North (m)', color=MUTED)
        ax.legend(frameon=False, fontsize=8.5, loc='upper center', bbox_to_anchor=(0.5, -0.13), ncol=2)
        ax = axes[1]
        style(ax)
        for mode in ('auto', 'guided'):
            key = next((k for k, v in results.items() if v['_'][:2] == (case, mode)), None)
            if key is None:
                continue
            _, _, log, idx, d = results[key]['_']
            t = log['t'][idx] - log['t'][idx[0]]
            ax.plot(t, d, color=COLORS[mode], lw=2,
                    label=f"{LABELS[mode]}: RMS {results[key]['rms_m']:.1f} m, max {results[key]['max_m']:.0f} m")
        ax.set_xlabel('Time after capture (s)', color=MUTED)
        ax.set_ylabel('Distance from planned path (m)', color=MUTED)
        ax.set_ylim(bottom=0)
        ax.legend(frameon=False, fontsize=8.5, loc='upper right')
        fig.suptitle(TITLES.get(case, case), color=INK, fontsize=12, x=0.01, ha='left')
        fig.tight_layout()
        fig.savefig(os.path.join(a.out, f'{case}.png'), dpi=150)
        plt.close(fig)

    table = {k: {m: round(v, 2) for m, v in s.items() if m != '_'} for k, s in results.items()}
    json.dump(table, open(os.path.join(a.out, 'results.json'), 'w'), indent=2)
    print(f"{'run':22s} {'RMS m':>7s} {'legs m':>7s} {'p95 m':>7s} {'max m':>7s} {'max bank':>9s} {'time s':>7s}")
    for k, s in table.items():
        print(f"{k:22s} {s['rms_m']:7.1f} {s['legs_rms_m']:7.1f} {s['p95_m']:7.1f} {s['max_m']:7.1f} {s['max_bank_deg']:9.1f} {s['duration_s']:7.0f}")


TITLES = {'calm': 'Calm air', 'wind': 'Steady 8 m/s wind from the west',
          'gusty': '8 m/s wind from the west with 3 m/s turbulence'}

if __name__ == '__main__':
    main()
