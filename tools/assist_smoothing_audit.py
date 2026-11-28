"""Audit sparse human telemetry separately from synthetic 100 Hz C comparisons."""
import argparse
import collections
import csv
import hashlib
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('record', type=Path)
p.add_argument('output', type=Path)
a = p.parse_args()
a.output.mkdir(parents=True, exist_ok=True)
rows = list(csv.DictReader(a.record.open(encoding='utf-8-sig')))
t = np.array([float(r['timestampMs']) for r in rows]) / 1000
t -= t[0]
summary = {'source': str(a.record.resolve()), 'sha256': hashlib.sha256(a.record.read_bytes()).hexdigest(),
           'frames': len(rows), 'duration_s': float(t[-1]),
           'firmware': dict(collections.Counter(r['firmware'] for r in rows)),
           'limitation': '10 Hz received frames, not complete 100 Hz controller history; no interpolation of human data.',
           'reason': dict(collections.Counter(r['assistUnavailableReason'] for r in rows)), 'sides': {}}
fig, axes = plt.subplots(3, 1, figsize=(12, 8), sharex=True, layout='constrained')
for i, side in enumerate(('left', 'right')):
    def col(name):
        return np.array([float(r.get(side+name) or 'nan') for r in rows])
    stage = np.array([col('TraceTorqueStage'+str(k)+'Nm') for k in range(9)])
    phase = col('TracePhase')
    valid = np.isfinite(stage[8])
    adjacent = valid[1:] & valid[:-1] & (np.diff(t) < .15)
    delta = np.abs(np.diff(stage[8]))[adjacent]
    reset = [json.loads(r['resetSummary'])[i]['count'] for r in rows if r.get('resetSummary')]
    summary['sides'][side] = {
        'complete_trace_frames': int(valid.sum()), 'finite_phase_frames': int(np.isfinite(phase).sum()),
        'moving_over20dps_without_phase_frames': int((~np.isfinite(phase) & valid & (np.abs(col('VelocityDegS')) > 20)).sum()),
        'raw_peak_nm': float(np.nanmax(np.abs(stage[0]))), 'output_peak_nm': float(np.nanmax(np.abs(stage[8]))),
        'max_adjacent_approx100ms_delta_nm': float(delta.max()),
        'adjacent_delta_over2nm': int((delta > 2).sum()),
        'motion_zero_with_quality_stage_over0_3nm': int(((np.abs(stage[2]) > .3) & (np.abs(stage[3]) < .1)).sum()),
        'direction_zero_with_motion_stage_over0_3nm': int(((np.abs(stage[3]) > .3) & (np.abs(stage[4]) < .1)).sum()),
        'reset_count_increase': reset[-1]-reset[0],
        'quality_stage_unchanged': bool(np.all(stage[1, valid] == stage[2, valid])),
    }
    axes[i].plot(t, stage[0], color='#94a3b8', lw=1, label='Raw profile (recorded)')
    axes[i].plot(t, stage[8], color=['#2563eb', '#d97706'][i], lw=1.3, label='Final command (recorded)')
    axes[i].set_ylabel(side.title()+' torque / Nm'); axes[i].legend(loc='upper right', ncol=2)
    axes[2].plot(t, 100*phase, lw=1, label=side.title())
axes[0].set_title('Human trial 0.11.47 — received 10 Hz samples; gaps are not interpolated')
axes[2].set_ylabel('Internal = final phase / %');axes[2].set_xlabel('Elapsed / s');axes[2].legend()
for ax in axes: ax.grid(alpha=.2)
fig.savefig(a.output/'recorded-chain.png', dpi=160);plt.close(fig)

data = {k: np.genfromtxt(a.output/(k+'-synthetic.csv'), delimiter=',', names=True)
        for k in ('before', 'after')}
summary['synthetic'] = {}
fig, axes = plt.subplots(3, 1, figsize=(11, 8), layout='constrained')
for scenario, title in enumerate(('1 Hz smooth phase', '1 Hz with +/-2% phase perturbation at 10 Hz', '2 Hz smooth phase')):
    metrics = {}
    for label, d in data.items():
        d = d[(d['scenario'] == scenario) & (d['side'] == 0)]
        y = d['output_nm'];dy = np.diff(y)
        metrics[label] = {'peak_nm': float(np.max(np.abs(y))),
            'rms_slew_nm_s': float(np.sqrt(np.mean((dy/.01)**2))),
            'max_tick_delta_nm': float(np.max(np.abs(dy))),
            'rms_second_difference_nm': float(np.sqrt(np.mean(np.diff(y, n=2)**2)))}
        mask=(d['time_s'] >= 8) & (d['time_s'] < 10)
        axes[scenario].plot(d['time_s'][mask]-8,y[mask],label='0.11.47' if label=='before' else '0.11.48',lw=1.5)
        if scenario == 0:
            peak = d[(d['time_s'] >= 8.5) & (d['time_s'] < 8.95)]
            metrics[label]['flex_peak_time_s'] = float(peak['time_s'][np.argmax(peak['output_nm'])]-8)
    summary['synthetic'][title]=metrics
    axes[scenario].set_title(title);axes[scenario].set_ylabel('Torque / Nm');axes[scenario].grid(alpha=.2);axes[scenario].legend()
axes[-1].set_xlabel('Synthetic time / s')
fig.suptitle('Actual C controller comparison — synthetic inputs, NOT a replay of the human trial')
fig.savefig(a.output/'synthetic-comparison.png',dpi=160);plt.close(fig)
(a.output/'audit.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(summary,ensure_ascii=False,indent=2))
