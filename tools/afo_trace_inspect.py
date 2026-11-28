"""Print an exact native replay frame as strict JSON; null means missing."""
import argparse
import json
import numpy as np
from afo_validation import COLS

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('trace');ap.add_argument('frame',type=int)
    a=ap.parse_args()
    with np.load(a.trace) as d:
        if not 0<=a.frame<len(d['t']):ap.error('Frame outside record')
        sides=[]
        for side in range(2):
            fields=dict(zip(COLS,d['result'][a.frame,side].tolist()))
            fields.update(angle_deg=float(d['q'][a.frame,side]),velocity_deg_s=float(d['velocity'][a.frame,side]),
                          offline_reference_hz=float(d['reference_hz'][a.frame,side]))
            sides.append({k:v if np.isfinite(v) else None for k,v in fields.items()})
        print(json.dumps(dict(frame=a.frame,dataset_time_s=float(d['t'][a.frame]),
            note='Replay-created identity, epoch=1. Source times are not original motor timestamps. AFO time mapping unvalidated.',
            left=sides[0],right=sides[1]),indent=2,allow_nan=False))
