"""Calibrate actual source-frame CSV; never substitutes public enc_velo for motor speed.

Required columns: segment,side,source_timestamp_us,source_count,epoch,
angle_deg,motor_velocity_deg_s,receive_timestamp_us. segment is static or motion;
side is left/right. Angles and motor velocities must already use hip coordinates.
Optional motor_velocity_timestamp_us is its effective measurement time; otherwise
source time is used and reported as a host-RX approximation, NOT hardware time.
"""
from __future__ import annotations
import argparse
import csv
from pathlib import Path
import numpy as np
from geometry_common import BENCH, PROVISIONAL, distribution, write_json, sha256

REQUIRED = {'segment','side','source_timestamp_us','source_count','epoch','angle_deg',
            'motor_velocity_deg_s','receive_timestamp_us'}


def noise(x):
    s = distribution(x)
    x = np.asarray(x)
    s['robust_sigma'] = 1.4826 * s['mad'] if s['n'] else None
    s['std_about_mean'] = float(np.std(x, ddof=1)) if len(x) > 1 else None
    return s


def lag_fit(t, q, mt, mv, max_lag):
    """Positive delay means motor speed lags angle-difference speed.

    v_diff lives at interval midpoint. Interpolate only inside one contiguous
    recording run. The residual bias is removed for lag estimation, not reporting.
    """
    if len(t) < 20:
        return None
    td = (t[1:] + t[:-1]) / 2
    vd = np.diff(q) / np.diff(t)
    dt = float(np.median(np.diff(t)))
    # Both endpoints use the same interior support for every candidate lag.
    keep = (td >= mt[0] + max_lag) & (td <= mt[-1] - max_lag)
    td, vd = td[keep], vd[keep]
    if len(td) < 20 or np.std(vd) < 1e-6:
        return None
    grid = np.linspace(-max_lag, max_lag, max(3, int(2 * max_lag / dt * 4) + 1))
    losses = []
    for lag in grid:
        residual = np.interp(td + lag, mt, mv) - vd
        losses.append(np.mean((residual - np.median(residual)) ** 2))
    k = int(np.argmin(losses)); lag = float(grid[k])
    aligned = np.interp(td + lag, mt, mv)
    residual = aligned - vd
    # Reversals require actual sign changes; matching is reported separately.
    def crossings(ts, vs):
        idx = np.flatnonzero(vs[:-1] * vs[1:] < 0)
        return [(float(ts[i] - vs[i]*(ts[i+1]-ts[i])/(vs[i+1]-vs[i])), int(np.sign(vs[i+1]))) for i in idx]
    a, b = crossings(td, vd), crossings(mt, mv)
    delays = []
    used = set()
    for te, direction in a:
        candidates = [(abs(tb - te - lag), j, tb) for j,(tb,d) in enumerate(b)
                      if d == direction and j not in used and abs(tb - te) <= max_lag]
        if candidates:
            _, j, tb = min(candidates); used.add(j); delays.append(tb-te)
    return {'estimated_motor_delay_s': lag, 'lag_at_search_boundary': k in (0,len(grid)-1),
            'lag_grid_step_s': float(grid[1]-grid[0]), 'aligned_sample_count': len(vd),
            'velocity_bias_deg_s': float(np.median(residual)),
            'residual_rms_deg_s': float(np.sqrt(np.mean(residual**2))),
            'residual_absolute_deg_s': distribution(np.abs(residual)),
            'aligned_correlation': float(np.corrcoef(vd, aligned)[0,1]) if np.std(aligned)>1e-12 else None,
            'reversal_response_delay_s': distribution(delays),
            'alignment_error_after_delay_s': distribution(np.asarray(delays)-lag),
            'lag_objective_range': float(max(losses)-min(losses))}


def calibrate(path, hardware_id, max_lag=.25, gap_factor=3.):
    with Path(path).open(newline='') as f:
        reader = csv.DictReader(f)
        if not REQUIRED.issubset(reader.fieldnames or []):
            raise ValueError('Missing columns: ' + ', '.join(sorted(REQUIRED-set(reader.fieldnames or []))))
        data = list(reader)
    if not data:
        raise ValueError('Empty CSV')
    if any(r['side'] not in ('left','right') or r['segment'] not in ('static','motion') for r in data):
        raise ValueError('side must be left/right; segment must be static/motion')
    sides = {}
    for side in ('left','right'):
        rows = [r for r in data if r['side']==side]
        if not rows:
            sides[side] = {'status':'NO_DATA'}; continue
        t = np.array([float(r['source_timestamp_us']) for r in rows])/1e6
        mt = np.array([float(r.get('motor_velocity_timestamp_us') or r['source_timestamp_us']) for r in rows])/1e6
        q = np.array([float(r['angle_deg']) for r in rows])
        mv = np.array([float(r['motor_velocity_deg_s']) for r in rows])
        rx = np.array([float(r['receive_timestamp_us']) for r in rows])/1e6
        control = np.array([float(r.get('control_timestamp_us') or 'nan') for r in rows])/1e6
        count = np.array([int(r['source_count']) for r in rows], dtype=np.int64)
        epoch = np.array([int(r['epoch']) for r in rows], dtype=np.int64)
        seg = np.array([r['segment'] for r in rows])
        valid = np.isfinite(t)&np.isfinite(mt)&np.isfinite(rx)&np.isfinite(q)&np.isfinite(mv)
        dt = np.diff(t); dc=np.diff(count); same=epoch[1:]==epoch[:-1]
        positive = dt[same & (dt>0) & (dc==1)]
        nominal = float(np.median(positive)) if len(positive) else None
        limit = nominal*gap_factor if nominal else 0.
        good_edge = same & (dt>0) & (dt<=limit) & (dc==1) & (np.diff(mt)>0) & valid[1:] & valid[:-1] & (seg[1:]==seg[:-1])
        # A constant position with increasing sequence is NOT a duplicate.
        diagnostics = {'rows': len(rows), 'nonfinite_rows': int((~valid).sum()),
            'duplicate_source_frames': int((same&(dc==0)&(dt==0)).sum()),
            'same_count_new_time': int((same&(dc==0)&(dt!=0)).sum()),
            'same_time_new_count': int((same&(dt==0)&(dc!=0)).sum()),
            'time_rollbacks': int((same&(dt<0)).sum()),
            'count_rollbacks': int((same&(dc<0)).sum()),
            'missing_source_counts': int(np.maximum(dc[same]-1,0).sum()),
            'epoch_changes': int((~same).sum()),
            'large_intervals': int((same&(dt>limit)).sum()),
            'negative_receive_age': int(((rx<t)&valid).sum())}
        # Never differentiate or estimate delay across anomalies/epoch/segment boundaries.
        starts = np.r_[0, np.flatnonzero(~good_edge)+1]
        stops = np.r_[starts[1:],len(rows)]
        statq=[];statv=[];statdiff=[];motion=[];static_runs=[]
        for start,stop in zip(starts,stops):
            if stop-start<3 or not valid[start:stop].all(): continue
            if seg[start]=='static':
                qr=q[start:stop];vr=mv[start:stop]
                statq.extend(qr-np.median(qr)); statv.extend(vr-np.median(vr))
                statdiff.extend(np.diff(qr)/np.diff(t[start:stop]))
                static_runs.append({'samples':stop-start,'motor_velocity_median_deg_s':float(np.median(vr))})
            else:
                fit=lag_fit(t[start:stop],q[start:stop],mt[start:stop],mv[start:stop],max_lag)
                if fit: motion.append(fit)
        age=(rx-t)[valid & (rx>=t)]
        sides[side]={'status':BENCH, 'raw_diagnostics':diagnostics,
            'source_interval_s':distribution(positive), 'nominal_source_interval_s':nominal,
            'receive_minus_source_age_s':distribution(age),
            'control_minus_source_age_s':distribution((control-t)[valid & np.isfinite(control) & (control>=t)]),
            'control_freshness_status':BENCH if np.isfinite(control).any() else 'NOT_MEASURED',
            'motor_timestamp_provenance':'explicit_effective_timestamp' if all(r.get('motor_velocity_timestamp_us') for r in rows) else 'source_frame_time_proxy',
            'freshness_caveat':'RX minus source is transport/queue age only; control-time freshness needs control_timestamp_us and is not inferred from this field.',
            'angle_static_noise_deg':noise(statq),
            'diff_velocity_static_noise_deg_s':noise(statdiff),
            'motor_velocity_static_noise_deg_s':noise(statv),
            'static_runs':static_runs,'motion_runs':motion,
            'delay_summary_s':distribution([r['estimated_motor_delay_s'] for r in motion]),
            'missing_measurements':([ 'static_noise' ] if not statq else []) + (['dynamic_alignment_and_agreement'] if not motion else [])}
    return {'schema':1,'scope':'hardware_only','status':BENCH,
            'hardware_id':hardware_id,'deployment_validated':False,
            'evidence':[{'file':str(Path(path).resolve()),'sha256':sha256(path),'kind':'USER_SUPPLIED_BENCH_CSV'}],
            'units':{'angle':'deg','velocity':'deg/s','time':'s'},
            'method_assumptions':{'source':'UNVALIDATED_INITIAL_ASSUMPTION',
                'lag_search_limit_s':max_lag,'gap_factor':gap_factor,
                'note':'Descriptive measurements, not automatically approved operating limits; no gain or threshold multiplier is claimed measured.'},
            'measured':sides}


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('csv',type=Path); ap.add_argument('--hardware-id',required=True)
    ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--max-lag-s',type=float,default=.25)
    ap.add_argument('--gap-factor',type=float,default=3.)
    args=ap.parse_args()
    if not 0<args.max_lag_s<2 or not 1<args.gap_factor<100: ap.error('invalid lag/gap options')
    if args.output.resolve()==args.csv.resolve(): ap.error('output must differ from input')
    if args.output.exists():
        import json
        old=json.loads(args.output.read_text())
        if old.get('scope')!='hardware_only': ap.error('refusing to overwrite a non-hardware config')
    write_json(args.output,calibrate(args.csv,args.hardware_id,args.max_lag_s,args.gap_factor))
    print(args.output)

if __name__=='__main__': main()
