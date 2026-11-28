"""Replay a CRC-verified continuous task subset and score activity-flag proxies.

Activity_Flag is a task-active annotation, not a turn yaw label or a guarantee
that a zero means standing. Labels remain offline and never enter Native.run.
"""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
from afo_validation import (Native, C, COLS, digest, write_json, write_csv,
                            summarize, aggregate, save_trace, ROOT, SOURCES)

def evaluate(folder,out):
    out.mkdir(parents=True,exist_ok=True)
    files=SOURCES+['tools/afo_task_validation.py','tools/afo_validation.py']+[
        str(x.relative_to(ROOT)) for x in (ROOT/'main/include').glob('*.h')]
    frozen={x:digest(ROOT/x,'sha256') for x in files}
    write_json(out/'source-fingerprint.json',frozen)
    manifest=json.loads((folder/'members.json').read_text())
    members={x['member']:x for x in manifest['members']}
    # Refuse silently accepting a partly downloaded subset.
    expected={(s,task) for s in ('BT18','BT19','BT20') for task in
        ('turn_and_step','cutting','meander','normal_walk','start_stop')}
    seen=set();native=Native(out/'native');rows=[];latencies=[];inputs=[]
    for name,entry in sorted(members.items()):
        p=Path(name)
        if p.name.lower()!='exo.csv':continue
        task=p.parent.name;subject=next(x for x in p.parts if x.startswith('BT'))
        cohort=next(x for x in ('turn_and_step','cutting','meander','normal_walk','start_stop') if task.startswith(x))
        seen.add((subject,cohort))
        path=folder/entry['local'];flagentry=members[str(p.parent/'Activity_Flag.csv')]
        flagpath=folder/flagentry['local']
        for f,e in ((path,entry),(flagpath,flagentry)):
            if digest(f,'sha256')!=e['sha256']:raise ValueError('Member hash mismatch')
        with path.open() as f:header=next(csv.reader(f))
        fields=['time','hip_angle_l','hip_angle_r','hip_angle_l_velocity','hip_angle_r_velocity']
        data=np.loadtxt(path,delimiter=',',skiprows=1,usecols=[header.index(x) for x in fields],ndmin=2)
        with flagpath.open() as f:flagheader=next(csv.reader(f))
        flags=np.loadtxt(flagpath,delimiter=',',skiprows=1,usecols=[flagheader.index(x) for x in ['time','left','right']],ndmin=2)
        if not np.array_equal(data[:,0],flags[:,0]):raise ValueError('Unsynchronized activity flag')
        if not np.isin(flags[:,1:],[0,1]).all():raise ValueError('Non-boolean task flag')
        t=data[::2,0];q=-data[::2,1:3];v=-data[::2,3:5];active=flags[::2,1:]>0
        r=native.run(t,q,v);ref=np.full_like(q,np.nan)
        base=dict(dataset='task_agnostic',subject=subject,trial=task,split='external_descriptive',cohort=cohort)
        for suffix,mask in [('',np.ones_like(active)),('_active',active),('_inactive',~active)]:
            rows+=summarize(t,q,r,ref,mask,dict(base,cohort=cohort+suffix))
        key=subject+'_'+task
        save_trace(out/'traces',key,t,q,v,r,ref,dict(base,activity_member=flagentry['member']))
        np.savez_compressed(out/'traces'/(key+'_activity.npz'),t=t,active=active)
        inputs.append(dict(subject=subject,trial=task,frames=len(t),duration_s=float(t[-1]-t[0]),
            input_sha256=entry['sha256'],activity_sha256=flagentry['sha256'],source_member=name))
        # Only start_stop gets this descriptive boundary analysis. Activity flag
        # is a proxy, not independent evidence for exact standstill onset.
        if cohort=='start_stop':
            for side in range(2):
                boundaries=np.flatnonzero(np.diff(active[:,side].astype(int)))+1
                for a,b in zip(boundaries,np.r_[boundaries[1:],len(t)]):
                    beginning=bool(active[a,side])
                    hit=(r[a:b,side,C['afo_valid']]>0) if beginning else (r[a:b,side,C['state']]==4)
                    found=np.flatnonzero(hit)
                    latencies.append(dict(subject=subject,trial=task,side=side,
                        flag_boundary_s=float(t[a]),kind='flag_on_to_valid' if beginning else 'flag_off_to_stopped',
                        delay_s=float(t[a+found[0]]-t[a]) if len(found) else None,
                        censored=not len(found),window_s=float(t[b-1]-t[a]),
                        already_in_target_state=bool(hit[0])))
        print('PASS',subject,task,len(t),'frames',flush=True)
    if seen!=expected:raise ValueError(f'Incomplete task subset: {expected-seen}; unexpected {seen-expected}')
    subjects,summary=aggregate(rows)
    write_csv(out/'trial-metrics.csv',rows);write_csv(out/'subject-metrics.csv',subjects)
    write_csv(out/'activity-boundaries.csv',latencies);write_json(out/'summary.json',summary)
    write_json(out/'input-manifest.json',inputs)
    if frozen!={x:digest(ROOT/x,'sha256') for x in files}:raise RuntimeError('Source changed')
    write_json(out/'run.json',dict(complete_selected_subset=True,subjects=3,trials=len(inputs),
        frames=sum(x['frames'] for x in inputs),main_chain_mismatches=0,source_unchanged=True,
        note='Complete trial, selected tasks/subjects only; not the complete dataset. No frequency truth supplied.'))

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('data',type=Path);ap.add_argument('output',type=Path)
    a=ap.parse_args();evaluate(a.data,a.output)
