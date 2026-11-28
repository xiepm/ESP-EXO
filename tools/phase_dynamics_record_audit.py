"""Inspect phase core vs full-trace coverage. No interpolation or turn inference."""
import argparse,collections,csv,hashlib,json,struct
from pathlib import Path
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('record',type=Path);p.add_argument('output',type=Path)
a=p.parse_args();rows=list(csv.DictReader(a.record.open(encoding='utf-8-sig')))
start=int(rows[0]['timestampMs'])
def f(w,k):return struct.unpack('<f',struct.pack('<HH',*w[k:k+2]))[0]
def u(w,k):return w[k]+65536*w[k+1]
summary={'source':str(a.record.resolve()),'sha256':hashlib.sha256(a.record.read_bytes()).hexdigest(),
 'frames':len(rows),'duration_s':(int(rows[-1]['timestampMs'])-start)/1000,
 'core_frames':sum(bool(r.get('phaseCore')) for r in rows),
 'turn_label_source':'User screenshot annotation, not an IMU-derived label.',
 'imu_columns':[k for k in rows[0] if any(k.lower().startswith(x) for x in ('imu','gyro','yaw','accel','waist','bodygyro','bodyaccel'))], 'sides':{}}
frames=[]
for i,side in enumerate(['left','right']):
 reasons=collections.Counter();trace_count=geom=0
 for r in rows:
  w=json.loads(r.get('phaseTraceWords') or '[null,null]')[i]
  c=json.loads(r.get('phaseCore') or 'null');t=(int(r['timestampMs'])-start)/1000
  if w:
   trace_count+=1;geom+=w[88]
   if r[side+'TimePhasePercent'] and not r[side+'PhasePercent']:reasons[str((u(w,66),u(w,94),u(w,62)))]+=1
  if 22<=t<=29:
   frames.append({'elapsed_s':t,'side':side,'quality_percent':r[side+'ConfidencePercent'],
    'internal_percent':None if not c else c[side+'PhasePercent'],
    'final_percent':r[side+'PhasePercent'] or None,'permit':None if not c else bool(c['flags']&(1<<(i+2))),
    'trace_available':bool(w),'inhibit':u(w,66) if w else None,'updates':u(w,94) if w else None,
    'window_rejections':u(w,96) if w else None,'event_innovation':f(w,58) if w else None,
    'frequency_hz':f(w,46) if w else None,'events':json.loads(r[side+'TraceEvents'] or '[]')})
 summary['sides'][side]={'complete_trace':trace_count,'geometry_updates_in_received_windows':geom,
  'final_invalid_with_A_valid_received_reasons_inhibit_updates_reject':dict(reasons)}
a.output.mkdir(parents=True,exist_ok=True)
(a.output/'dynamic-audit.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
(a.output/'turn-window.json').write_text(json.dumps(frames,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(summary,ensure_ascii=False,indent=2))
