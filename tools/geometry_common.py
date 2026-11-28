"""Shared offline utilities. Human statistics and hardware evidence are separate."""
from __future__ import annotations
import hashlib
import json
from pathlib import Path
import numpy as np

PROVISIONAL = 'PROVISIONAL_NOT_HARDWARE_CALIBRATED'
PUBLIC = 'PUBLIC_DATA_STATISTIC'
BENCH = 'HARDWARE_BENCH_MEASURED'
WORN = 'HUMAN_WEAR_VALIDATED'
ASSUMPTION = 'UNVALIDATED_INITIAL_ASSUMPTION'


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + '\n')


def sha256(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for b in iter(lambda: f.read(1024 * 1024), b''):
            h.update(b)
    return h.hexdigest()


def distribution(values):
    x = np.asarray(values, dtype=float).ravel()
    x = x[np.isfinite(x)]
    if not len(x):
        return {'n': 0, 'quantiles': {}, 'median': None, 'mad': None}
    qs = [0, .01, .05, .25, .5, .75, .95, .99, 1]
    bins, edges = np.histogram(x, bins=40)
    median = float(np.median(x))
    return {'n': len(x), 'quantiles': {str(q): float(v) for q, v in zip(qs, np.quantile(x, qs))},
            'median': median, 'mad': float(np.median(np.abs(x - median))),
            'histogram': {'counts': bins.tolist(), 'edges': edges.tolist()}}


def wrap(x):
    return (np.asarray(x) + .5) % 1. - .5


def circular_metrics(estimate, reference):
    mask = np.isfinite(estimate) & np.isfinite(reference)
    e = wrap(np.asarray(estimate)[mask] - np.asarray(reference)[mask])
    if not len(e):
        return {'n': 0, 'mae_cycle': None, 'rmse_cycle': None, 'p95_cycle': None, 'circular_bias_cycle': None}
    return {'n': len(e), 'mae_cycle': float(np.mean(np.abs(e))),
            'rmse_cycle': float(np.sqrt(np.mean(e * e))),
            'p95_cycle': float(np.quantile(np.abs(e), .95)),
            'circular_bias_cycle': float(np.angle(np.mean(np.exp(2j * np.pi * e))) / (2 * np.pi))}


def finite_runs(mask):
    edges = np.diff(np.r_[False, mask, False].astype(int))
    return zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1))


def reference_at(t, reference, query):
    """Circular interpolation only across adjacent finite labels, never across NaN."""
    t=np.asarray(t);reference=np.asarray(reference);query=np.asarray(query)
    j=np.searchsorted(t,query,side='left');j=np.clip(j,1,len(t)-1)
    a,b=reference[j-1],reference[j]
    out=(a+wrap(b-a)*(query-t[j-1])/(t[j]-t[j-1]))%1
    out[(query<t[0])|(query>t[-1])|~np.isfinite(a)|~np.isfinite(b)]=np.nan
    return out
