"""Frozen batch-3 descriptive replay of real firmware C; never hardware I/O.

Run with .venv/bin/python. See docs/e-bgpo/AFO_AUXILIARY_BATCH3_PROTOCOL.md.
All inputs are causal; future HS events are used exclusively in Python scoring.
"""
from __future__ import annotations
import argparse
import ctypes
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import time
import zipfile
import numpy as np
from geometry_data_audit import read_columns, digest, EXO_FIELDS, GP_FIELDS

ROOT=Path(__file__).resolve().parent.parent
SOURCES=['tools/afo_validation_bridge.c']+['main/'+x+'.c' for x in (
    'exo_afo','exo_afo_observer','exo_geometry_observer','exo_event_validator',
    'exo_phase_mapping','exo_phase_portrait','exo_motion_observation','exo_phase_estimator','exo_phase_control')]
COLS=('time_phase geometry_phase internal_phase final_phase main_valid simulated_permission main_hz main_rate '
      'oscillator_phase afo_reference afo_hz afo_rate reconstruction residual residual_rms afo_valid reference_valid '
      'oscillator_available state reasons generation initialized rate_valid dt source_us sample_us output_us source_count '
      'event_id event_us confirmation_us mapping_reason time_mapping_validated residual_support fresh data_valid '
      'reset_reason inhibit_reasons offset fundamental_amplitude residual_tau main_state').split()
C={k:i for i,k in enumerate(COLS)}

def write_json(path,data):
    def clean(x):
        if isinstance(x,dict):return {str(k):clean(v) for k,v in x.items()}
        if isinstance(x,(list,tuple)):return [clean(v) for v in x]
        if isinstance(x,np.generic):return clean(x.item())
        if isinstance(x,float) and not np.isfinite(x):return None
        return x
    path.write_text(json.dumps(clean(data),indent=2,allow_nan=False)+'\n')

class Native:
    def __init__(self,out):
        out.mkdir(parents=True,exist_ok=True)
        cc=ROOT/'.venv/lib/python3.12/site-packages/ziglang/zig'
        cmd=[str(cc),'cc','-std=c11','-O2','-Wall','-Wextra','-Werror','-shared','-fPIC',
             '-DEXO_GEOMETRY_SAMPLES=384','-DEXO_GEOMETRY_HISTORY_CAPACITY=128',
             '-Itools/host_fakes','-Imain/include']+SOURCES+['-lm','-o',str(out.resolve()/'replay.so')]
        write_json(out/'build-command.json',cmd)
        subprocess.run(cmd,cwd=ROOT,check=True)
        self.lib=ctypes.CDLL(str(out.resolve()/'replay.so'))
        self.fn=self.lib.afo_validation_batch
        ptr=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
        self.fn.argtypes=[ctypes.c_size_t,ptr,ptr,ptr,ptr];self.fn.restype=ctypes.c_int
    def run(self,t,q,v):
        t,q,v=[np.ascontiguousarray(x,dtype=np.float64) for x in (t,q,v)]
        if (t.ndim!=1 or not len(t) or q.shape!=(len(t),2) or v.shape!=q.shape
            or not np.isfinite(t).all() or not (np.diff(t)>0).all()):raise ValueError('Invalid replay input')
        r=np.full((len(t),2,len(COLS)),np.nan)
        code=self.fn(len(t),t,q,v,r)
        if code:raise RuntimeError(f'Native replay failed ({code}); -4 means main-chain changed')
        if np.any(r[:,:,C['time_mapping_validated']]):raise AssertionError('Unexpected time mapping claim')
        init=r[:,:,C['initialized']]>0
        if np.any(r[:,:,C['rate_valid']][init]) or np.isfinite(r[:,:,C['afo_rate']][init]).any():
            raise AssertionError('Initialization must not be cadence acceleration')
        return r

def hs_reference(t,hs):
    """Offline stride-average frequency, no interpolation across missing labels."""
    f=np.full_like(hs,np.nan,dtype=float);change=np.zeros_like(hs,dtype=bool)
    for side in range(2):
        h=hs[:,side];good=np.isfinite(h)&(h>=0)&(h<=1)
        wraps=np.flatnonzero(good[1:]&good[:-1]&(np.diff(h)<-.5))+1
        previous=None
        for a,b in zip(wraps[:-1],wraps[1:]):
            period=t[b]-t[a]
            if not good[a:b+1].all() or not .35<=period<=3:
                previous=None;continue
            advance=np.unwrap(h[a:b+1]*2*np.pi)[-1]/(2*np.pi)-h[a]
            if not .9<=advance<=1.1:
                previous=None;continue
            hz=1/period;f[a:b,side]=hz
            if previous is not None and abs(hz-previous)>=.10:change[a:b,side]=True
            previous=hz
    return f,change

def finite_mean(x):
    x=np.asarray(x);x=x[np.isfinite(x)]
    return float(x.mean()) if len(x) else None

def summarize(t,q,r,ref,cohort,meta):
    rows=[]
    for side in range(2):
        z=r[:,side];mask=cohort[:,side];n=int(mask.sum())
        if not n:continue
        av=z[:,C['afo_valid']]>0;mv=z[:,C['main_valid']]>0
        gt=np.isfinite(ref[:,side]);common=mask&av&mv&gt
        row=dict(meta,side=side,frames=n,reference_frames=int((mask&gt).sum()),
                 common_frames=int(common.sum()),equivalence_mismatches=0)
        for label in ['oscillator_available','afo_valid','reference_valid','main_valid','simulated_permission']:
            row[label+'_coverage']=float(np.mean(z[mask,C[label]]>0))
        for name,valid,col in [('afo',av,'afo_hz'),('main',mv,'main_hz')]:
            score=mask&valid&gt
            row[name+'_score_frames']=int(score.sum())
            row[name+'_mae_hz']=finite_mean(abs(z[score,C[col]]-ref[score,side]))
            row[name+'_common_mae_hz']=finite_mean(abs(z[common,C[col]]-ref[common,side]))
        row['common_delta_afo_minus_main_hz']=None if not common.any() else row['afo_common_mae_hz']-row['main_common_mae_hz']
        # Score both available and valid reconstruction; never hide poor fits by only showing valid.
        for label,m in [('available',z[:,C['oscillator_available']]>0),('valid',av)]:
            e=z[mask&m,C['residual']];e=e[np.isfinite(e)]
            row['reconstruction_'+label+'_rms_deg']=float(np.sqrt(np.mean(e*e))) if len(e) else None
        first=np.flatnonzero(av)
        row['first_valid_s']=float(t[first[0]]-t[0]) if len(first) else None
        row['never_acquired']=not len(first)
        row['duration_s']=float(t[-1]-t[0])
        row['lost_coverage']=float(np.mean(z[mask,C['state']]==3))
        row['stopped_coverage']=float(np.mean(z[mask,C['state']]==4))
        row['initializations']=int(z[mask,C['initialized']].sum())
        rows.append(row)
    return rows

def save_trace(out,key,t,q,v,r,ref,meta):
    out.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(out/(key+'.npz'),t=t,q=q,velocity=v,result=r,reference_hz=ref)
    write_json(out/(key+'.json'),dict(meta,columns=COLS,
        missing='NaN remains missing; phases are never interpolated',
        source_identity='created replay epoch=1, count=index+1; source_us relative to first frame + 1000000'))

def aggregate(rows):
    metrics=['afo_valid_coverage','reference_valid_coverage','main_valid_coverage',
        'afo_mae_hz','main_mae_hz','afo_common_mae_hz','main_common_mae_hz',
        'common_delta_afo_minus_main_hz','reconstruction_available_rms_deg','first_valid_s',
        'lost_coverage','stopped_coverage']
    groups={};subject_rows=[]
    for row in rows:
        key=(row['dataset'],row['cohort'],row['subject'])
        groups.setdefault(key,[]).append(row)
    for (dataset,cohort,subject),rr in sorted(groups.items()):
        x=dict(dataset=dataset,cohort=cohort,subject=subject,trials=len({z['trial'] for z in rr}),
               frames=sum(z['frames'] for z in rr),common_frames=sum(z['common_frames'] for z in rr))
        for m in metrics:x[m]=finite_mean([z[m] if z[m] is not None else np.nan for z in rr])
        subject_rows.append(x)
    summary=[];rng=np.random.default_rng(20261127)
    for dataset,cohort in sorted({(x['dataset'],x['cohort']) for x in subject_rows}):
        rr=[x for x in subject_rows if x['dataset']==dataset and x['cohort']==cohort]
        x=dict(dataset=dataset,cohort=cohort,subjects=len(rr),trials=sum(z['trials'] for z in rr),
               frames=sum(z['frames'] for z in rr),common_frames=sum(z['common_frames'] for z in rr))
        for m in metrics:x[m]=finite_mean([z[m] if z[m] is not None else np.nan for z in rr])
        delta=np.array([z['common_delta_afo_minus_main_hz'] for z in rr if z['common_delta_afo_minus_main_hz'] is not None])
        x['paired_subjects']=len(delta)
        x['paired_delta_subject_bootstrap_95ci']=np.quantile(rng.choice(delta,(2000,len(delta)),replace=True).mean(axis=1),[.025,.975]).tolist() if len(delta)>=3 else None
        summary.append(x)
    return subject_rows,summary

def write_csv(path,rows):
    if not rows:return
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)

def synthetic(native,out):
    rows=[];checks=[]
    for case in ['steady','tempo_ramp','asymmetric','pause_resume','start_stop','aperiodic']:
        t=np.arange(0,40,.01);f=np.ones((len(t),2))
        if case=='tempo_ramp':f[:]=np.clip(1+(t[:,None]-10)*.05,1,1.5)
        if case=='asymmetric':f[:,1]=1.2
        phase=np.cumsum(f*.01,axis=0);phase-=phase[0];phase[:,1]+=.5
        q=10+20*np.cos(2*np.pi*phase);v=-40*np.pi*f*np.sin(2*np.pi*phase)
        if case=='asymmetric':q[:,1]=10+(q[:,1]-10)*.6;v[:,1]*=.6
        if case in ['pause_resume','start_stop']:
            still=(t>=12)&(t<18) if case=='pause_resume' else (t<5)|(t>=30)
            q[still]=q[np.flatnonzero(still)[0]] if case=='pause_resume' else 30
            v[still]=0;f[still]=np.nan
        if case=='aperiodic':
            perturb=(t>=15)&(t<20);q[perturb,0]+=12*np.sin(31*t[perturb]);f[perturb,0]=np.nan
        r=native.run(t,q,v);meta=dict(dataset='synthetic',subject='analytic',trial=case,split='contract',cohort=case)
        rows+=summarize(t,q,r,f,np.ones_like(q,dtype=bool),meta)
        save_trace(out/'traces',case,t,q,v,r,f,meta)
        if case=='pause_resume':
            for side in range(2):
                stopped=np.flatnonzero((t>=12)&(t<18)&(r[:,side,C['state']]==4))
                acquired=np.flatnonzero((t>=18)&(r[:,side,C['afo_valid']]>0))
                assert len(stopped) and not np.any(r[(t>=14)&(t<18),side,C['afo_valid']])
                checks.append(dict(case=case,side=side,stop_delay_s=float(t[stopped[0]]-12),
                    recovery_delay_s=float(t[acquired[0]]-18) if len(acquired) else None))
        if case=='steady':
            late=t>=25
            assert np.all(r[late,:,C['afo_valid']])
            assert np.mean(abs(r[late,:,C['afo_hz']]-1))<.04
    write_json(out/'synthetic-checks.json',checks)
    return rows

def public_corpus(native,args,out):
    split=json.loads((args.data/'subject_split.json').read_text())['subjects']
    split={s:k for k,v in split.items() for s in v}
    publisher={x['key']:x for x in json.loads((args.data/'zenodo-record.json').read_text())['files']}
    rows=[];manifest=[];selected=set();trials=0;seen_subjects=set();traced=set()
    for archive in sorted(args.data.glob('AB??.zip')):
        if args.subjects and archive.stem not in args.subjects:continue
        seen_subjects.add(archive.stem)
        checksum=digest(archive,'md5')
        if 'md5:'+checksum!=publisher[archive.name]['checksum']:raise ValueError('Publisher checksum mismatch')
        with zipfile.ZipFile(archive) as z:
            names=sorted(x for x in z.namelist() if x.endswith('/exo.csv') and not x.startswith('__MACOSX/'))
            for name in names:
                trial=Path(name).parent.name;subject=archive.stem;mode=trial.split('_')[0]
                exo=read_columns(z,name,EXO_FIELDS)
                gp=read_columns(z,str(Path(name).parent/'gp.csv'),GP_FIELDS)
                cache=args.cache/subject/(trial+'.npz')
                with np.load(cache) as d:
                    raw=(exo[:,0],-np.rad2deg(exo[:,1:3]),-np.rad2deg(exo[:,3:5]),gp[:,1:3])
                    if not np.array_equal(exo[:,0],gp[:,0]):raise ValueError('Unsynchronized labels')
                    for k,value in zip(('t','q','dataset_velocity','hs'),raw):
                        if not np.array_equal(d[k],value,equal_nan=True):raise ValueError(f'Cache differs: {cache} {k}')
                t,q,v,hs=raw
                ref,change=hs_reference(t,hs)
                # Labels are evaluated at the same retained timestamps, no input resampling.
                t,q,v,ref,change=[x[::2] for x in (t,q,v,ref,change)]
                r=native.run(t,q,v)
                base=dict(dataset='molinaro34',subject=subject,trial=trial,split=split[subject],cohort=mode)
                rows+=summarize(t,q,r,ref,np.ones_like(q,dtype=bool),base)
                if change.any():rows+=summarize(t,q,r,ref,change,dict(base,cohort='tempo_change_proxy'))
                rom=np.array([np.nanpercentile(q[:,s],95)-np.nanpercentile(q[:,s],5) if np.isfinite(q[:,s]).any() else np.nan for s in range(2)])
                if np.isfinite(rom).all() and rom.min()>=8 and rom.max()/rom.min()>=1.25:
                    rows+=summarize(t,q,r,ref,np.ones_like(q,dtype=bool),dict(base,cohort='amplitude_asymmetry_proxy'))
                if mode not in selected or subject+'/'+trial in args.trace_trial:
                    selected.add(mode);traced.add(subject+'/'+trial);save_trace(out/'traces',subject+'_'+trial,t,q,v,r,ref,base)
                manifest.append(dict(subject=subject,trial=trial,archive=archive.name,member=name,
                    archive_md5=checksum,cache_sha256=digest(cache,'sha256'),frames=len(t),cache_equal_raw=True))
                trials+=1
        print(f'PASS {archive.stem}: total {trials} trials; ZIP checksum/cache identity/main-chain equivalence',flush=True)
    expected=set(args.subjects) if args.subjects else {f'AB{i:02}' for i in range(1,35)}
    if seen_subjects!=expected or (not args.subjects and trials!=5364):
        raise ValueError('Incomplete requested public corpus')
    if set(args.trace_trial)-traced:raise ValueError('Requested trace trial not found')
    write_json(out/'public-input-manifest.json',manifest)
    return rows

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('output',type=Path)
    ap.add_argument('--data',type=Path,default=ROOT/'output/e-bgpo/data')
    ap.add_argument('--cache',type=Path,default=ROOT/'output/e-bgpo/public/cache')
    ap.add_argument('--subjects',nargs='+')
    ap.add_argument('--trace-trial',action='append',default=[],help='Also retain SUBJECT/TRIAL full frame trace')
    ap.add_argument('--synthetic-only',action='store_true')
    args=ap.parse_args();out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    started=time.time()
    files=SOURCES+[str(p.relative_to(ROOT)) for p in (ROOT/'main/include').glob('*.h')]+[
        'tools/afo_validation.py','tools/geometry_data_audit.py','docs/e-bgpo/AFO_AUXILIARY_BATCH3_PROTOCOL.md']
    before={x:digest(ROOT/x,'sha256') for x in files}
    write_json(out/'source-fingerprint.json',before)
    native=Native(out/'native');rows=synthetic(native,out)
    if not args.synthetic_only:rows+=public_corpus(native,args,out)
    subjects,summary=aggregate(rows)
    write_csv(out/'trial-metrics.csv',rows);write_csv(out/'subject-metrics.csv',subjects)
    write_json(out/'summary.json',summary)
    after={x:digest(ROOT/x,'sha256') for x in files}
    if before!=after:raise RuntimeError('Sources changed during validation')
    write_json(out/'run.json',dict(elapsed_s=time.time()-started,source_unchanged=True,
        main_chain_mismatches=0,rows=len(rows),subjects_requested=args.subjects,
        complete_molinaro_corpus=not args.synthetic_only and not args.subjects,
        firmware_modified=False,device_accessed=False,columns=COLS))
    print('COMPLETE',out,flush=True)

if __name__=='__main__':main()
