"""Audit exported synchronous diagnostics without inventing missing control samples."""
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

REASONS = ['nonzero', 'level_zero', 'stop', 'input', 'range_rearm_config',
           'phase', 'startup', 'quality', 'amplitude', 'speed', 'direction',
           'profile', 'limit', 'reject', 'send', 'below_0.0005Nm']

def analyze(recording, output):
    output.mkdir(parents=True, exist_ok=True)
    with recording.open(encoding='utf-8-sig', newline='') as f:
        rows = list(csv.DictReader(f))
    t = np.array([float(r['timestampMs']) for r in rows]); t = (t-t[0])/1000
    result = dict(recording=str(recording), sha256=hashlib.sha256(recording.read_bytes()).hexdigest(),
                  samples=len(rows), duration_s=t[-1], sides={},
                  note='Counters partition executed ticks in received windows, not wall time. '
                  'Primary reason uses firmware priority; overlapping flags are not added. '
                  '10 Hz angle differences are interval averages, not instantaneous velocity.')
    fig, axes = plt.subplots(4, 2, figsize=(15, 10), sharex=True, layout='constrained')
    for col, side in enumerate(['left', 'right']):
        def values(suffix):
            return np.array([float(r[side+suffix]) if r[side+suffix] else np.nan for r in rows])
        diag = [r for r in rows if r[side+'SyncWindowTicks']]
        # A retransmitted sample must never count a diagnostic window twice.
        keys = [(r['webSession'],r['streamSequence'],r['sampleSequence']) for r in diag]
        assert len(keys) == len(set(keys)), 'Duplicate diagnostic samples'
        assert not any(int(r[side+'SyncFlags']) & (1 << 11) for r in diag), 'Saturated counters'
        for r in diag:
            assert sum(int(r[side+f'SyncReason{i}Ticks']) for i in range(16)) == int(r[side+'SyncWindowTicks'])
        counts = [sum(int(r[side+f'SyncReason{i}Ticks']) for r in diag) for i in range(16)]
        total, zero = sum(counts), sum(counts[1:])
        q, v, tau, phase = [values(k) for k in ['PositionDeg','VelocityDegS','AppliedTorqueNm','PhasePercent']]
        motor = values('MotorTorqueNm')
        dt, dq = np.diff(t), np.diff(q)
        conflict = (dq < -.5) & (tau[1:] > .05)
        gaps = []
        start = None
        for i, missing in enumerate(np.isnan(phase)):
            if missing and start is None: start = i
            if start is not None and (not missing or i == len(rows)-1):
                end = i if missing else i-1
                gaps.append(dict(start_s=float(t[start]), end_s=float(t[end]),
                                 samples=end-start+1, span_s=float(t[end]-t[start])))
                start = None
        side_result = dict(diagnostic_windows=len(diag), ticks=total, zero_ticks=zero,
            zero_percent=100*zero/total,
            reasons={name:dict(ticks=n, all_tick_percent=100*n/total,
                      zero_tick_percent=100*n/zero if i else None)
                     for i,(name,n) in enumerate(zip(REASONS,counts))},
            phase_present=int(np.isfinite(phase).sum()),
            phase_missing_with_speed_above_20=int(np.sum(np.isnan(phase)&(abs(v)>20))),
            phase_gaps=sorted(gaps,key=lambda g:g['span_s'],reverse=True)[:5],
            command_mean_absolute_nm=float(np.mean(abs(tau))),
            command_min_nm=float(tau.min()), command_max_nm=float(tau.max()),
            nonzero_sample_count=int(np.sum(abs(tau)>=.0005)),
            opposing_reported_speed=int(np.sum((abs(tau)>.05)&(abs(v)>5)&(tau*v<0))),
            positive_motor_during_negative_speed={str(th):int(np.sum((motor>th)&(v < -5))) for th in [.1,.5,1]},
            positive_during_angle_fall=[dict(time_s=float(t[i+1]),dq_deg=float(dq[i]),
                reported_velocity=float(v[i+1]),command_nm=float(tau[i+1])) for i in np.flatnonzero(conflict)],
            snapshot_faults=dict(collections.Counter(r[side+'SyncFaults'] for r in diag)))
        result['sides'][side]=side_result
        axes[0,col].plot(t,q,lw=.8); axes[0,col].set_title(side.capitalize())
        axes[1,col].plot(t,v,lw=.8,label='Reported velocity')
        axes[1,col].plot(t[1:],dq/dt,lw=.7,alpha=.6,label='10 Hz angle difference')
        axes[2,col].plot(t,phase,lw=.8)
        axes[3,col].plot(t,tau,lw=.8,label='Applied assist command')
        axes[3,col].plot(t,motor,lw=.6,alpha=.65,label='Motor torque feedback')
        axes[3,col].legend(fontsize=8)
        for ax,label in zip(axes[:,col],['Angle (deg)','Velocity (deg/s)','Phase (%)','Torque (Nm)']):
            ax.set_ylabel(label); ax.grid(alpha=.2)
        axes[3,col].set_xlabel('Seconds after recording start')
    versions=', '.join(sorted(set(r['firmware'] for r in rows)))
    fig.suptitle(f'{versions} recorded telemetry: phase gaps are preserved')
    fig.savefig(output/'overview.png',dpi=170); plt.close(fig)
    health={}
    for key in ['controlWindowHz','controlMeanExecutionUs','controlMaxExecutionUs',
                'controlMaxPeriodUs','controlDeadlineMisses','controlSkippedCycles']:
        a=np.array([float(r[key]) for r in rows if r[key]])
        health[key]=dict(samples=len(a),min=float(a.min()),median=float(np.median(a)),max=float(a.max()))
    result['health']=health
    (output/'recording_summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    with (output/'zero_reasons.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['side','reason','ticks','all_tick_percent','zero_tick_percent'])
        for side,s in result['sides'].items():
            for name,r in s['reasons'].items():w.writerow([side,name,*r.values()])
    print(json.dumps(result,ensure_ascii=False,indent=2))

if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('recording',type=Path);p.add_argument('output',type=Path)
    a=p.parse_args();analyze(a.recording,a.output)
