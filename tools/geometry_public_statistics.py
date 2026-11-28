"""Molinaro 2024 human-kinematic distributions; never estimates hardware noise.

Fixed subject split. Offline reference peaks use a separately declared prominence
hypothesis. Normal-gait parameter estimates use LG trials only. All other modes
remain available as separately reported cohorts, never silently pooled into LG.
"""
from __future__ import annotations
import argparse
import csv
import json
from pathlib import Path, PurePosixPath
import zipfile
import numpy as np
from scipy.signal import find_peaks
from geometry_common import PUBLIC, ASSUMPTION, distribution, finite_runs, write_json, sha256, wrap
from geometry_data_audit import EXO_FIELDS, GP_FIELDS, read_columns, digest, subject_split

REFERENCE_RULES={'statistics_schema':2,'source':ASSUMPTION,'peak_prominence_deg':8.,'minimum_peak_distance_s':.30,
                 'cycle_period_s':[.35,3.], 'minimum_cycle_excursion_deg':8.,
                 'hs_cycles_per_flex_cycle':[.5,1.5],
                 'note':'Offline reference segmentation assumptions, not measured normal ranges or hardware thresholds. No zero-phase filtering is used.'}


def references(t,q,hs):
    """Offline raw angle extrema and per-cycle HS-shift reference (no time warp)."""
    ref=np.full(len(t),np.nan);cycles=[]
    for start,stop in finite_runs(np.isfinite(q)&np.isfinite(t)):
        if stop-start<5:continue
        dt=float(np.median(np.diff(t[start:stop])))
        peaks,_=find_peaks(q[start:stop],prominence=REFERENCE_RULES['peak_prominence_deg'],
                           distance=max(1,int(REFERENCE_RULES['minimum_peak_distance_s']/dt)))
        peaks=peaks+start
        for a,b in zip(peaks[:-1],peaks[1:]):
            period=t[b]-t[a];z=q[a:b+1]
            if not (.35<=period<=3.) or np.ptp(z)<8.: continue
            ext=int(a+np.argmin(z))
            h=hs[a:b+1];has_label=bool(np.isfinite(h).all() and ((h>=0)&(h<=1)).all())
            endpoint=None;hs_flex=None
            if has_label:
                hu=np.unwrap(h*2*np.pi)/(2*np.pi)
                advance=float(hu[-1]-hu[0]);endpoint=advance-1.
                # Reject labels that do not cover approximately one stride; do not stretch them.
                if .5<=advance<=1.5:
                    ref[a:b]=(hu[:-1]-hu[0])%1.;hs_flex=float(h[0]%1)
                else:has_label=False
            cycles.append({'a':int(a),'b':int(b),'ext':ext,'te':float(t[a]),'period_s':float(period),
                'cadence_steps_min':float(120/period),'flexion_deg':float(q[a]),
                'extension_deg':float(q[ext]),'rom_deg':float(np.ptp(z)),
                'extension_phase_fraction':float((t[ext]-t[a])/period),
                'hs_label_eligible':has_label,'hs_phase_at_flex':hs_flex,
                'hs_endpoint_discrepancy_cycle':endpoint})
    return ref,cycles


def extract_subject(path,cache_dir):
    """Cache only kinematics/references/stats; model fitting happens separately."""
    cache=cache_dir/path.stem;cache.mkdir(parents=True,exist_ok=True)
    rows=[]
    with zipfile.ZipFile(path) as z:
        names=sorted(n for n in z.namelist() if n.endswith('/exo.csv') and not n.startswith('__MACOSX/'))
        for name in names:
            trial=PurePosixPath(name).parent.name
            exo=read_columns(z,name,EXO_FIELDS);gp=read_columns(z,str(PurePosixPath(name).parent/'gp.csv'),GP_FIELDS)
            if len(exo)!=len(gp) or not np.array_equal(exo[:,0],gp[:,0]):raise ValueError('Unsynchronized trial: '+name)
            t=exo[:,0]
            if not np.isfinite(t).all() or not (np.diff(t)>0).all():raise ValueError('Invalid time: '+name)
            q=-np.rad2deg(exo[:,1:3]);v=-np.rad2deg(exo[:,3:5]);hs=gp[:,1:3]
            refs=[];sidecycles=[]
            for side in range(2):
                ref,cycles=references(t,q[:,side],hs[:,side]);refs.append(ref);sidecycles.append(cycles)
            for side,cycles in enumerate(sidecycles):
                opposite=sidecycles[1-side]
                for c in cycles:
                    a,b=c['a'],c['b'];period=c['period_s'];zq=q[a:b+1,side];zv=v[a:b+1,side]
                    center=(np.max(zq)+np.min(zq))/2;amplitude=np.ptp(zq)/2
                    cv=float(np.nanmedian(zv));x=(zq-center)/amplitude;y=-(zv-cv)/(amplitude*2*np.pi/period)
                    radius=np.hypot(x,y);phase=np.unwrap(np.arctan2(y,x))/(2*np.pi)
                    # Fixed 101-point cycle trajectory prevents sample-rate weighting.
                    grid=np.linspace(t[a],t[b],101)
                    xx=np.interp(grid,t[a:b+1],x);yy=np.interp(grid,t[a:b+1],y)
                    c['portrait_radius']=radius[np.linspace(0,len(radius)-1,101).astype(int)].tolist()
                    c['trajectory_step_distance']=np.hypot(np.diff(xx),np.diff(yy)).tolist()
                    c['portrait_x']=xx.tolist();c['portrait_y']=yy.tolist()
                    c['portrait_backward_fraction']=float(np.mean(np.diff(phase)<-1e-4))
                    c['center_deg']=float(center);c['amplitude_deg']=float(amplitude);c['velocity_center_deg_s']=cv
                    # Local reversal excursion 30/50/100 ms after raw event, explicitly time-dependent.
                    for delay in (.03,.05,.1):
                        c[f'flex_reversal_{int(delay*1000)}ms_deg']=float(q[a,side]-np.interp(t[a]+delay,t[a:b+1],zq))
                        c[f'extension_reversal_{int(delay*1000)}ms_deg']=float(np.interp(min(t[c['ext']]+delay,t[b]),t[a:b+1],zq)-q[c['ext'],side])
                    oc=next((d for d in opposite if d['a']<=a<d['b']),None)
                    if oc is not None:
                        oq=q[oc['a']:oc['b']+1,1-side];ov=v[oc['a']:oc['b']+1,1-side]
                        oa=np.ptp(oq)/2;om=(np.max(oq)+np.min(oq))/2
                        c['contra_q_normalized'] = float((q[a,1-side]-om)/oa)
                        c['contra_v_normalized'] = float(v[a,1-side]/(oa*2*np.pi/oc['period_s']))
                        c['relative_period_difference'] = float(abs(period-oc['period_s'])/((period+oc['period_s'])/2))
                        c['rom_ratio_left_to_right'] = float(c['rom_deg']/oc['rom_deg'] if side==0 else oc['rom_deg']/c['rom_deg'])
                        c['contra_flex_age_fraction']=float((t[a]-t[oc['a']])/oc['period_s'])
                        c['contra_extension_age_fraction']=float((t[a]-t[oc['ext']])/oc['period_s']) if oc['ext']<=a else None
                        c['delta_q_deg']=float(q[a,side]-q[a,1-side]);c['delta_v_deg_s']=float(v[a,side]-v[a,1-side])
                    c.update(subject=path.stem,trial=trial,side=['left','right'][side],mode=trial.split('_')[0])
                    rows.append(c)
            np.savez_compressed(cache/(trial+'.npz'),t=t,q=q,dataset_velocity=v,hs=hs,reference=np.column_stack(refs))
    write_json(cache/'cycles.json',rows)
    write_json(cache/'manifest.json',{'archive_sha256':sha256(path),'reference_rules':REFERENCE_RULES,'trials':len(names),'cycles':len(rows)})
    return rows


SCALARS=['period_s','cadence_steps_min','flexion_deg','extension_deg','rom_deg','extension_phase_fraction',
         'hs_phase_at_flex','hs_endpoint_discrepancy_cycle','center_deg','amplitude_deg','velocity_center_deg_s',
         'flex_reversal_30ms_deg','flex_reversal_50ms_deg','flex_reversal_100ms_deg',
         'extension_reversal_30ms_deg','extension_reversal_50ms_deg','extension_reversal_100ms_deg',
         'portrait_backward_fraction','contra_q_normalized','contra_v_normalized',
         'relative_period_difference','rom_ratio_left_to_right','contra_flex_age_fraction',
         'contra_extension_age_fraction','delta_q_deg','delta_v_deg_s']


def aggregate(rows):
    result={k:distribution([r[k] for r in rows if r.get(k) is not None]) for k in SCALARS}
    for k in ['portrait_radius','trajectory_step_distance','trajectory_reference_distance']:
        result[k]=distribution([v for r in rows for v in r.get(k,[])])
    # A phase distribution is circular; provide circular center/concentration too.
    phases=[r['hs_phase_at_flex'] for r in rows if r.get('hs_phase_at_flex') is not None]
    if phases:
        z=np.mean(np.exp(2j*np.pi*np.asarray(phases)))
        result['hs_phase_at_flex'].update(circular_mean=float(np.angle(z)/(2*np.pi)%1),resultant_length=float(abs(z)))
    return result


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--data',type=Path,default=Path('output/e-bgpo/data'))
    ap.add_argument('--output',type=Path,default=Path('output/e-bgpo/public'))
    ap.add_argument('--allow-partial',action='store_true',help='Development only; never emits a complete-corpus claim')
    args=ap.parse_args();cache=args.output/'cache';cache.mkdir(parents=True,exist_ok=True)
    split=json.loads((args.data/'subject_split.json').read_text())
    if split!=subject_split():raise ValueError('Subject split changed')
    entries={e['key']:e for e in json.loads((args.data/'zenodo-record.json').read_text())['files']}
    allrows=[];available=[];missing=[]
    for subject in sum(split['subjects'].values(),[]):
        path=args.data/(subject+'.zip');entry=entries[path.name]
        if not path.exists():missing.append(subject);continue
        algo,expected=entry['checksum'].split(':')
        if path.stat().st_size!=entry['size'] or digest(path,algo)!=expected:raise ValueError('Archive checksum mismatch: '+subject)
        manifest=cache/subject/'manifest.json'
        valid=manifest.exists() and json.loads(manifest.read_text()).get('reference_rules')==REFERENCE_RULES and json.loads(manifest.read_text()).get('archive_sha256')==sha256(path)
        rows=json.loads((cache/subject/'cycles.json').read_text()) if valid else extract_subject(path,cache)
        allrows.extend(rows);available.append(subject);print('EXTRACTED',subject,len(rows),'cycles',flush=True)
    if missing and not args.allow_partial:raise ValueError('Missing subjects: '+','.join(missing))
    # Reference trajectory is trained only on LG training subjects. Distance is
    # nearest Euclidean distance to that learned curve, not adjacent step length.
    templates={}
    for side in ('left','right'):
        rr=[r for r in allrows if r['subject'] in split['subjects']['train'] and r['side']==side and r['mode']=='LG']
        if not rr: continue
        xy=np.array([[x,y] for r in rr for x,y in zip(r['portrait_x'],r['portrait_y'])])
        phase=np.arctan2(xy[:,1],xy[:,0])%(2*np.pi)
        nodes=(np.arange(64)+.5)*2*np.pi/64
        curve=[]
        for node in nodes:
            m=abs((phase-node+np.pi)%(2*np.pi)-np.pi)<=np.pi/64
            curve.append(np.median(xy[m],axis=0) if m.any() else [np.cos(node),np.sin(node)])
        curve=np.array(curve)
        templates[side]={'source':PUBLIC,'fit_subjects':split['subjects']['train'],'cohort':'LG',
                         'xy':curve.tolist(),'bin_count_assumption':64}
        for r in allrows:
            if r['side']!=side:continue
            points=np.column_stack([r['portrait_x'],r['portrait_y']])
            # Distance to each closed-curve line segment; no forced phase match.
            a=curve;b=np.roll(curve,-1,axis=0);d=b-a
            delta=points[:,None,:]-a[None,:,:]
            u=np.clip(np.sum(delta*d[None,:,:],axis=2)/np.maximum(np.sum(d*d,axis=1),1e-12),0,1)
            distance=np.sqrt(np.sum((delta-u[:,:,None]*d[None,:,:])**2,axis=2)).min(axis=1)
            r['trajectory_reference_distance']=distance.tolist()
    write_json(args.output/'training_portrait_templates.json',templates)
    summary={'schema':1,'scope':'public_human_motion_only','source':PUBLIC,
        'dataset_doi':'10.5061/dryad.8kprr4xsv','available_subjects':available,'missing_subjects':missing,
        'complete_corpus':not missing,'reference_rules':REFERENCE_RULES,'split':split['subjects'],
        'not_hardware_noise':True,'cohorts':{}}
    for group,subjects in split['subjects'].items():
        summary['cohorts'][group]={}
        for side in ('left','right'):
            summary['cohorts'][group][side]={}
            for cohort in ('LG','OTHER'):
                rr=[r for r in allrows if r['subject'] in subjects and r['side']==side and ((r['mode']=='LG')==(cohort=='LG'))]
                summary['cohorts'][group][side][cohort]={'cycle_count':len(rr),'subjects':sorted({r['subject'] for r in rr}), 'distributions':aggregate(rr)}
    write_json(args.output/'human_motion_statistics.json',summary)
    # Initial limits are train-only empirical 1-99% ranges, never safety bounds.
    params={'schema':1,'scope':'public_human_motion_only','source':PUBLIC,'complete_corpus':not missing,
            'population':'LG complete cycles under declared offline segmentation assumptions',
            'selection_rule':'train empirical quantiles .01/.99; independent coverage reported on validation/test',
            'hardware_calibration_file':'config/e-bgpo/hardware_calibration.json','sides':{},'validation':{}}
    for side in ('left','right'):
        stats=summary['cohorts']['train'][side]['LG']['distributions'];params['sides'][side]={}
        for field in ['period_s','rom_deg','flex_reversal_50ms_deg','portrait_radius','trajectory_step_distance','trajectory_reference_distance','relative_period_difference']:
            s=stats[field]
            if s['n']:
                params['sides'][side][field]={'low':s['quantiles']['0.01'],'high':s['quantiles']['0.99'],
                    'source':PUBLIC,'evidence':'human_motion_statistics.json#/cohorts/train/'+side+'/LG/distributions/'+field,
                    'hardware_validated':False,'wear_validated':False}
        for group in ('validation','test'):
            rr=[r for r in allrows if r['subject'] in split['subjects'][group] and r['side']==side and r['mode']=='LG']
            for field,bounds in params['sides'][side].items():
                values=np.array([v for r in rr for v in (r.get(field,[]) if isinstance(r.get(field),list) else [r.get(field)]) if v is not None])
                params['validation'][group+'/'+side+'/'+field]={'n':len(values),
                    'inside_train_1_99_fraction':float(np.mean((values>=bounds['low'])&(values<=bounds['high']))) if len(values) else None}
    write_json(args.output/'geometry_parameters.json',params)
    with (args.output/'cycle_statistics.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=['subject','trial','mode','side']+SCALARS,extrasaction='ignore');w.writeheader();w.writerows(allrows)
    report=['# Molinaro 人体运动统计','',f'已验证归档 {len(available)}/34，被试划分固定。完整数据：{not missing}。',
        '所有统计属于公开人体数据；不代表本机噪声、驱动器延迟或穿戴验证。',
        'LG 与其他运动模式分开。周期/事件参考来自编码器离线峰值，不冒充足底实测事件。',
        'gp_hs 仅用于离线评价。每个屈髋周期减去该周期起点的 HS 相位，不拉伸时间；端点偏差单独统计。',
        '分位数与直方图见 human_motion_statistics.json；逐周期数据见 cycle_statistics.csv。',
        '候选范围仅由训练 LG 的 1%/99% 分位数产生；验证/测试覆盖率见 geometry_parameters.json。',
        '这些覆盖率是人体范围迁移验证，不是相位准确率或硬件阈值验收。','',
        '| 集合 | 侧 | LG 周期 | 周期 P01/P50/P99 (s) | ROM P01/P50/P99 (deg) |','|---|---|---:|---|---|']
    for group in ('train','validation','test'):
        for side in ('left','right'):
            st=summary['cohorts'][group][side]['LG'];ds=st['distributions']
            fmt=lambda k:'/'.join(f'{ds[k]["quantiles"].get(s,float("nan")):.3f}' for s in ['0.01','0.5','0.99'])
            report.append(f'| {group} | {side} | {st["cycle_count"]} | {fmt("period_s")} | {fmt("rom_deg")} |')
    (args.output/'threshold_report.md').write_text('\n'.join(report)+'\n')
    print('COMPLETE',not missing,'cycles',len(allrows),flush=True)

if __name__=='__main__':main()
