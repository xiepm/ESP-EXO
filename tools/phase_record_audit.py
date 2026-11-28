"""Audit exported phase-trace CSV. Reference is retrospective event time, not independent truth.

No device I/O. Does not interpolate missing observations or replay a fictional 100 Hz input.
"""
import argparse
import collections
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics
import struct


def u64(words, i):
    return sum(words[i + k] << (16 * k) for k in range(4))


def f32(words, i):
    return struct.unpack('<f', struct.pack('<HH', *words[i:i + 2]))[0]


def error_stats(values):
    return {'n': len(values), 'rmse_pp': math.sqrt(statistics.mean(v * v for v in values)),
            'mae_pp': statistics.mean(abs(v) for v in values)} if values else {'n': 0}


def audit(path, destination):
    rows = list(csv.DictReader(path.open(encoding='utf-8-sig', newline='')))
    if not rows:
        raise ValueError('Empty recording')
    decoded = [json.loads(r['phaseTraceWords']) if r['phaseTraceWords'] else [None, None] for r in rows]
    start = int(rows[0]['timestampMs'])
    summary = {'source': str(path.resolve()), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
               'frames': len(rows), 'duration_s': (int(rows[-1]['timestampMs']) - start) / 1000,
               'trace_pair_missing_frames': sum(not any(pair) for pair in decoded),
               'sequence_gaps': sum(max(0, int(b['sampleSequence']) - int(a['sampleSequence']) - 1)
                                    for a, b in zip(rows, rows[1:])),
               'drop_flags': sum(r['droppedSincePrevious'] == 'true' for r in rows),
               'real_output_enabled_frames': sum(r['realOutputEnabled'] == 'true' for r in rows),
               'max_abs_applied_nm': max(abs(float(r[s + 'AppliedTorqueNm'] or 0))
                                         for r in rows for s in ['left', 'right']),
               'reference_note': 'Retrospective interpolation between accepted flexion peaks, same sensor/event evidence; NOT independent gait truth. Errors use each observation own effective time. No 100 Hz reconstruction.',
               'sides': {}}
    frame_details = []
    for side_index, side in enumerate(['left', 'right']):
        words = [d[side_index] for d in decoded]
        complete = [w for w in words if w]
        events = [e for r in rows for e in json.loads(r[side + 'TraceEvents'] or '[]')]
        cycles = [e for e in events if e['kind'] == 1 and e['accepted'] and e['completeCycle']]
        missing = [w for r, w in zip(rows, words) if w and r[side + 'TimePhasePercent'] and not r[side + 'GeometryPhasePercent']]
        valid = {name: sum(bool(r[side + name + 'PhasePercent']) for r in rows) for name in ['Time', 'Geometry', '']}
        result = {'complete_trace': len(complete), 'valid_frames': valid,
                  'B_missing_with_A_valid': len(missing),
                  'B_missing_reasons': dict(collections.Counter(hex(w[64]) for w in missing)),
                  'estimator_states': dict(collections.Counter(r[side + 'TraceEstimatorState'] for r in rows)),
                  'resets': sum(w[99] for w in complete), 'lost_events': sum(w[87] for w in complete),
                  'accepted_complete_flexion_cycles': len(cycles),
                  'event_delay_ms_median': statistics.median((e['tcUs'] - e['teUs']) / 1000 for e in cycles) if cycles else None,
                  'event_delay_ms_max': max(((e['tcUs'] - e['teUs']) / 1000 for e in cycles), default=None),
                  'complete_flexion_delay_above_250ms': sum(e['tcUs'] - e['teUs'] > 250000 for e in cycles)}
        errors = collections.defaultdict(list)
        common = collections.defaultdict(list)
        for r, w in zip(rows, words):
            if not w:
                continue
            row_errors = {}
            for field, time_word in [('Time', 18), ('Geometry', 22), ('', 10)]:
                value = r[side + field + 'PhasePercent']
                if not value:
                    continue
                t = u64(w, time_word)
                cycle = next((e for e in cycles if e['cycleStartUs'] <= t < e['teUs']), None)
                if not cycle:
                    continue
                reference = (t - cycle['cycleStartUs']) / (cycle['teUs'] - cycle['cycleStartUs'])
                error = ((float(value) / 100 - reference + .5) % 1 - .5) * 100
                name = field or 'Final'
                row_errors[name] = error
                errors[name].append(error)
            if len(row_errors) == 3:
                for name, error in row_errors.items():
                    common[name].append(error)
            frame_details.append({'side': side, 'elapsed_s': (int(r['timestampMs']) - start) / 1000,
                'sample': int(r['sampleSequence']), 'observation_flags': hex(w[64]),
                'input_rejection': hex(w[60]), 'estimator_rejection': hex(w[62]),
                'window_rejection': hex(w[96]), 'geometry_innovation_cycle': f32(w, 56),
                'resets': w[99], 'estimator_state': r[side + 'TraceEstimatorState'],
                'geometry_age_ms': (u64(w, 10) - u64(w, 26)) / 1000 if u64(w, 26) else None})
        result['event_time_agreement_available'] = {n: error_stats(v) for n, v in errors.items()}
        result['event_time_agreement_common_frames'] = {n: error_stats(v) for n, v in common.items()}
        summary['sides'][side] = result
    destination.mkdir(parents=True, exist_ok=True)
    (destination / 'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False) + '\n')
    with (destination / 'frames.csv').open('w', newline='') as f:
        if frame_details:
            writer = csv.DictWriter(f, fieldnames=list(frame_details[0]));writer.writeheader();writer.writerows(frame_details)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    t = np.array([(int(r['timestampMs']) - start) / 1000 for r in rows])
    for name, limits in [('overview', (0, summary['duration_s'])), ('detail', (16, 25))]:
        fig, axes = plt.subplots(4, 2, figsize=(15, 10), sharex=True, layout='constrained')
        for i, side in enumerate(['left', 'right']):
            axes[0, i].set_title(side.capitalize() + ' hip')
            angle = [float(r[side + 'PositionDeg']) if r[side + 'PositionDeg'] else np.nan for r in rows]
            axes[0, i].plot(t, angle, color='#334155', linewidth=1);axes[0, i].set_ylabel('Angle (deg)')
            for j, (field, title, color) in enumerate([('Time', 'A: event-time (%)', '#0284c7'),
                        ('Geometry', 'B: geometric (%)', '#0d9488'), ('', 'Final valid phase (%)', '#9333ea')], 1):
                values = np.array([float(r[side + field + 'PhasePercent']) if r[side + field + 'PhasePercent'] else np.nan for r in rows])
                # Break cycle wraps using additional NaN separators, retaining real points.
                xx, yy = [], []
                for k, v in enumerate(values):
                    if k and np.isfinite(v) and np.isfinite(values[k-1]) and values[k-1]-v>50:
                        xx.append(np.nan);yy.append(np.nan)
                    xx.append(t[k]);yy.append(v)
                axes[j, i].plot(xx, yy, color=color, linewidth=1)
                axes[j, i].set_ylabel(title);axes[j, i].set_ylim(-5, 105)
                if field == 'Geometry':
                    invalid = np.array([bool(r[side+'TimePhasePercent']) and not bool(r[side+'GeometryPhasePercent']) for r in rows])
                    axes[j, i].scatter(t[invalid], np.full(sum(invalid), 4), color='#dc2626', s=6, label='B invalid while A valid')
                    axes[j, i].legend(loc='upper right', fontsize=8)
                if field == '':
                    resets = [k for k, d in enumerate(decoded) if d[i] and d[i][99]]
                    for k in resets:axes[j, i].axvline(t[k], color='#dc2626', alpha=.6, linewidth=.8)
            for ax in axes[:, i]:ax.grid(alpha=.18);ax.set_xlim(*limits)
            axes[-1, i].set_xlabel('Seconds since first recorded sample')
        fig.suptitle(path.stem + ': recorded observations (gaps retained; final red lines = estimator resets)')
        fig.savefig(destination / (name + '.png'), dpi=150)
        fig.savefig(destination / (name + '.svg'))
        plt.close(fig)
    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('csv', type=Path);p.add_argument('output', type=Path)
    a = p.parse_args();audit(a.csv, a.output)
