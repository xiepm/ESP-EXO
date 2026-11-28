#!/usr/bin/env python3
"""Isolate layer-2 event handling. Never reconstruct missing encoder measurements."""
import argparse
import csv
import io
import json
import subprocess
from pathlib import Path

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('record', type=Path)
p.add_argument('binary', type=Path, help='compiled tools/phase_event_record_replay.c')
p.add_argument('output', type=Path)
a = p.parse_args()
a.output.mkdir(parents=True, exist_ok=True)
with a.record.open(encoding='utf-8-sig') as f:
    rows = list(csv.DictReader(f))
times = [int(r['leftTraceControlUs']) for r in rows if r.get('leftTraceControlUs')]
events = {}
for r in rows:
    for side, name in enumerate(('left', 'right')):
        for e in json.loads(r.get(name+'TraceEvents') or '[]'):
            key = (side, e['coordinateEpoch'], e['id'])
            if key in events and events[key] != e:
                raise ValueError(f'Conflicting event {key}')
            events[key] = e
if len({key[1] for key in events}) != 1:
    raise ValueError('Isolated replay requires a single coordinate epoch')
ordered = sorted(events.items(), key=lambda row: row[1]['tcUs'])
# One CSV frame can lack trace; use the waveform clock to retain its end time.
begin = times[0]
end = begin + (((int(rows[-1]['timestampMs'])-int(rows[0]['timestampMs'])) & 0xffffffff)*1000)
lines = [f'{begin} {end} {len(ordered)}']
for (side, _, _), e in ordered:
    lines.append(' '.join(map(str, [side, e['id'], e['kind'], int(e['accepted']),
        int(e['completeCycle']), e['teUs'], e['tcUs'], e['cycleStartUs'],
        e['periodS'] or 0, e['excursionDeg'] or 0, e['quality'] or 0,
        e['timingResolutionUs'] or 0])))
source = '\n'.join(lines)+'\n'
(a.output/'recorded-events.txt').write_text(source)
result = subprocess.run([str(a.binary.resolve())], input=source, text=True, capture_output=True, check=True)
(a.output/'event-replay.csv').write_text(result.stdout)
frames = list(csv.DictReader(io.StringIO(result.stdout)))
summary = {'source': str(a.record.resolve()), 'assumptions': [
    '10 ms test control clock; continuous fresh source; no reconstructed encoder samples',
    'recorded own-side events delivered at first test tick >= confirmation time',
    'no geometric updates; no motion/actuator gate simulation; not a full recording replay'], 'window_s': [29.2, 32.3], 'sides': {}}
for side, name in enumerate(('left', 'right')):
    selected = [r for r in frames if int(r['side']) == side and 29.2 <= float(r['elapsed_s']) <= 32.3]
    spans, start = [], None
    for r in selected:
        t = float(r['elapsed_s'])
        if r['valid'] == '0' and start is None:
            start = t
        if r['valid'] == '1' and start is not None:
            spans.append([start, t, round(t-start, 3)])
            start = None
    if start is not None:
        t = float(selected[-1]['elapsed_s'])+.01
        spans.append([start, t, round(t-start, 3)])
    summary['sides'][name] = {'valid_frames': sum(r['valid']=='1' for r in selected),
        'frames': len(selected), 'invalid_spans_s': spans,
        'resets': sum(bool(int(r['updates']) & 32) for r in selected)}
(a.output/'event-replay-summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2)+'\n')
print(json.dumps(summary, ensure_ascii=False, indent=2))
