"""Seal batch-3 artifacts against frozen sources and the preceding batch.

Does not modify source, device, git index or previous verification artifacts.
The worst-trial list is explicitly post hoc, not a selection of primary scores.
"""
import argparse
import csv
import difflib
import hashlib
import json
from pathlib import Path
import statistics
import subprocess

ROOT=Path(__file__).resolve().parent.parent
FILES=['tools/'+x for x in ['afo_validation.py','afo_validation_bridge.c','afo_validation_test.py',
    'afo_public_task_subset.py','afo_task_validation.py','afo_trace_inspect.py','afo_validation_audit.py',
    'figures/gen_fig_afo_batch3.py']]+['docs/e-bgpo/'+x for x in [
    'AFO_AUXILIARY_BATCH3_PROTOCOL.md','AFO_AUXILIARY_BATCH3_20261127.md','TARGET_AFO_THREE_LAYER_ARCHITECTURE.md']]
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def save(path,data):path.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')

def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('output',type=Path)
    ap.add_argument('--recordings',type=Path)
    a=ap.parse_args();out=a.output.resolve()
    previous=json.loads((ROOT/'output/afo-batch2-20261127/verification.json').read_text())
    checked={}
    for label in ['source_sha256','unchanged_algorithm_sha256']:
        for name,value in previous[label].items():
            p=Path(name);p=p if p.is_absolute() else ROOT/p
            relative=str(p.relative_to(ROOT))
            if relative.startswith(('main/','web-bluetooth-console/')) or relative=='CMakeLists.txt':
                if sha(p)!=value:raise ValueError('Changed firmware/frontend source: '+name)
                checked[relative]=value
    firmware=previous['firmware']
    if sha(Path(firmware['path']))!=firmware['sha256']:raise ValueError('Existing firmware changed')
    for folder in ['evaluation','task-evaluation']:
        for name,value in json.loads((out/folder/'source-fingerprint.json').read_text()).items():
            if sha(ROOT/name)!=value:raise ValueError('Stale evaluation: '+name)
    with (out/'evaluation/trial-metrics.csv').open() as f:rows=list(csv.DictReader(f))
    modes={'LG','RA','RD','SA','SD','TR','TRA','TRB','ST'}
    eligible=[x for x in rows if x['dataset']=='molinaro34' and x['cohort'] in modes
              and x['afo_mae_hz'] and int(x['afo_score_frames'])>=100]
    worst=sorted(eligible,key=lambda x:float(x['afo_mae_hz']),reverse=True)[:20]
    with (out/'evaluation/posthoc-worst-trials.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(worst)
    if a.recordings:
        records=[]
        for p in sorted(a.recordings.glob('exo-walk-2026-11-27*.csv')):
            with p.open(encoding='utf-8-sig') as f:
                reader=csv.DictReader(f);rr=list(reader);keys=reader.fieldnames
            times=[float(r['timestampMs']) for r in rr if r.get('timestampMs')]
            fields=[k for k in keys if 'aux' in k.lower() or 'afo' in k.lower()]
            dt=statistics.median(b-a for a,b in zip(times,times[1:])) if len(times)>1 else None
            records.append(dict(path=str(p),sha256=sha(p),rows=len(rr),auxiliary_or_afo_fields=fields,
                auxiliary_nonempty={k:sum(bool(r.get(k)) for r in rr) for k in fields},
                median_timestamp_interval_ms=dt,
                usable_as_100hz_raw_sensor_replay=False,
                reason='Telemetry exports lack raw 100 Hz source frames; never upsample to reconstruct them'))
        save(out/'local-recording-audit.json',records)
    regressions=(out/'regression.log').read_text().splitlines()
    if len(regressions)!=15 or not all(x.startswith('PASS ') for x in regressions):
        raise ValueError('Native regression incomplete')
    if '\nOK\n' not in (out/'scoring-tests.log').read_text():raise ValueError('Scoring tests incomplete')
    patch=[]
    for name in FILES:
        before=out/'before'/name;old=before.read_text() if before.exists() else ''
        new=(ROOT/name).read_text()
        if any(line.rstrip()!=line for line in new.splitlines()):raise ValueError('New trailing whitespace: '+name)
        patch.extend(difflib.unified_diff(old.splitlines(True),new.splitlines(True),
            fromfile='a/'+name if before.exists() else '/dev/null',tofile='b/'+name))
    (out/'batch3.patch').write_text(''.join(patch))
    (out/'git-status-after.txt').write_text(subprocess.check_output(['git','status','--porcelain=v1'],cwd=ROOT,text=True))
    inputs=json.loads((out/'evaluation/public-input-manifest.json').read_text())
    taskrun=json.loads((out/'task-evaluation/run.json').read_text())
    outputs=['evaluation/run.json','evaluation/summary.json','evaluation/trial-metrics.csv',
        'evaluation/subject-metrics.csv','evaluation/public-input-manifest.json',
        'task-evaluation/run.json','task-evaluation/summary.json','task-evaluation/trial-metrics.csv',
        'task-evaluation/input-manifest.json','task-evaluation/activity-boundaries.csv',
        'task-data/members.json','regression.log','scoring-tests.log','batch3.patch']
    save(out/'verification.json',dict(date='2026-11-27',scope='frozen offline batch 3; no firmware changes or device access',
        changed_source_sha256={p:sha(ROOT/p) for p in FILES},unchanged_batch2_sources=checked,
        artifacts_sha256={p:sha(out/p) for p in outputs},existing_firmware=firmware,
        public_trials=len(inputs),public_frames=sum(x['frames'] for x in inputs),
        task_subset=taskrun,native_regressions=15,scoring_tests=4,
        full_workspace_diff_check='Existing CRLF changes produce whitespace warnings; no baseline files rewritten. Batch-3 files checked separately.',
        limitations=['Cross-device descriptive evaluation; no target WCET or device noise verification',
            'Task labels/proxies do not implement movement recognition',
            'No AFO feedback or new assistance veto',
            'Data include reused corpus; no fresh blinded test claim']))
    print('PASS sealed batch 3;',len(checked),'batch-2 firmware/frontend sources unchanged')

if __name__=='__main__':main()
