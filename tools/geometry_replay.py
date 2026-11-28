"""Fixed-split human evaluation of actual C G1/G2/G3/G4; labels evaluation-only."""
from __future__ import annotations
import argparse,csv,json
from pathlib import Path
import numpy as np
from geometry_common import write_json,sha256,circular_metrics,wrap,distribution,reference_at
from geometry_native import build,SOURCES,ROOT
from geometry_mapping_fit import trials

def match_events(pred,truth,tolerance=.1):
    used=set();errors=[];matched=[]
    for i,p in enumerate(pred):
        candidates=[(abs(p-t),j,t) for j,t in enumerate(truth) if j not in used and abs(p-t)<=tolerance]
        if candidates:
            _,j,t=min(candidates);used.add(j);errors.append(p-t);matched.append(i)
    return matched,errors

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--public',type=Path,default=Path('output/e-bgpo/public'))
    ap.add_argument('--model',type=Path,default=Path('output/e-bgpo/model/geometry_mapping.json'))
    ap.add_argument('--output',type=Path,default=Path('output/e-bgpo/replay'))
    args=ap.parse_args();out=args.output;out.mkdir(parents=True,exist_ok=True)
    model=json.loads(args.model.read_text());stats=json.loads((args.public/'human_motion_statistics.json').read_text())
    if not stats['complete_corpus']:raise ValueError('All 34 subjects required')
    for p,h in model['source_sha256'].items():
        if sha256(ROOT/p)!=h:raise ValueError('C changed after fitting; rerun training/validation before evaluating: '+p)
    native=build(out/'native');origin=model['origin_offset_cycle'];lut=model['selected_lut'];cache=args.public/'cache'
    rows=[];eventrows=[];reversals={'train':{'left':[],'right':[]},'validation':{'left':[],'right':[]},'test':{'left':[],'right':[]}}
    for group,subjects in model['split'].items():
        for subject in subjects:
            cycles=json.loads((cache/subject/'cycles.json').read_text());bucket={};events=[]
            for _,path in trials(cache,[subject]):
                z=np.load(path);t,q,v,ref=[z[k] for k in ('t','q','dataset_velocity','reference')]
                g1=native.legacy(t,q,v)
                g2=native.run(t,q,v,origin,calibrate=False)
                g3=native.run(t,q,v,origin,calibrate=True)
                g4=native.run(t,q,v,origin,lut=lut,calibrate=True,support=model['selected_support'])
                predictions={'G1_legacy':g1,'G2_portrait_M0':g2[:,:,2],'G3_event_M0':g3[:,:,2],'G4_event_selected_map':g4[:,:,2]}
                newref=np.column_stack([reference_at(t,ref[:,s],g4[:,s,18]) for s in range(2)])
                common=np.isfinite(ref)&np.isfinite(newref)
                for r in predictions.values():common&=np.isfinite(r)
                cohort='LG' if path.stem.startswith('LG_') else 'OTHER'
                for side,name in enumerate(['left','right']):
                    for algorithm,pred in predictions.items():
                        b=bucket.setdefault((cohort,name,algorithm),{'reference':[],'estimate':[],'common_ref':[],'common_est':[],'reference_n':0})
                        reference=ref if algorithm=='G1_legacy' else newref
                        eligible=np.isfinite(reference[:,side]);valid=eligible&np.isfinite(pred[:,side]);paired=common[:,side]
                        b['reference_n']+=int(eligible.sum());b['reference'].extend(reference[valid,side]);b['estimate'].extend(pred[valid,side])
                        b['common_ref'].extend(reference[paired,side]);b['common_est'].extend(pred[paired,side])
                    c=[c for c in cycles if c['trial']==path.stem and c['side']==name]
                    # Full finite kinematic interval for event evaluation, independent of missing HS labels.
                    for kind,code in [('flex',1),('extension',2)]:
                        truth=sorted(set(float(t[k]) for cc in c for k in ([cc['a'],cc['b']] if kind=='flex' else [cc['ext']])))
                        if not truth:continue
                        eventmask=(g4[:,side,8]==code)&(g4[:,side,10]>0)&(g4[:,side,9]>=truth[0])&(g4[:,side,9]<=truth[-1])
                        pred=g4[eventmask,side,9];matched,errors=match_events(pred,truth)
                        calibration=g4[eventmask,side,11]>0
                        unmatched=np.ones(len(pred),dtype=bool);unmatched[matched]=False
                        events.append({'cohort':cohort,'side':name,'kind':kind,'predicted':len(pred),'reference':len(truth),'matched':len(matched),
                            'timing_errors':errors,'calibrations':int(calibration.sum()),'unmatched_calibrations':int((unmatched&calibration).sum())})
                    rev=g4[g4[:,side,8]>0,side,12]
                    reversals[group][name].extend(rev.tolist())
            for (cohort,side,algorithm),b in bucket.items():
                own=circular_metrics(b['estimate'],b['reference']);paired=circular_metrics(b['common_est'],b['common_ref'])
                rows.append({'split':group,'subject':subject,'cohort':cohort,'side':side,'algorithm':algorithm,
                    'reference_n':b['reference_n'],'coverage':own['n']/b['reference_n'] if b['reference_n'] else None,
                    **{'own_'+k:v for k,v in own.items()},**{'common_'+k:v for k,v in paired.items()}})
            for cohort in ['LG','OTHER']:
                for side in ['left','right']:
                    for kind in ['flex','extension']:
                        ee=[e for e in events if e['cohort']==cohort and e['side']==side and e['kind']==kind]
                        a=sum(e['predicted'] for e in ee);b=sum(e['reference'] for e in ee);m=sum(e['matched'] for e in ee)
                        eventrows.append({'split':group,'subject':subject,'cohort':cohort,'side':side,'kind':kind,
                            'predicted':a,'reference':b,'matched':m,'precision':m/a if a else None,'recall':m/b if b else None,
                            'f1':2*m/(a+b) if a+b else None,'timing_error_s':distribution([v for e in ee for v in e['timing_errors']]),
                            'calibrations':sum(e['calibrations'] for e in ee),'unmatched_calibrations':sum(e['unmatched_calibrations'] for e in ee)})
            print('REPLAYED',group,subject,flush=True)
    with (out/'error_by_subject.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    write_json(out/'event_metrics.json',eventrows)
    write_json(out/'confirmed_reversal_distributions.json',{g:{s:distribution(v) for s,v in sides.items()} for g,sides in reversals.items()})
    summary={'status':'OFFLINE_PUBLIC_DATA_ONLY','model_sha256':sha256(args.model),'complete_subject_count':34,
        'motor_vs_difference_ablation':'NOT_AVAILABLE: enc_velo is filtered position difference, not motor feedback',
        'contralateral_false_correction_ablation':'NOT_ENABLED: diagnostic support only pending asymmetry validation',
        'event_reference':'Offline encoder peaks, not independent foot-contact events',
        'event_match_tolerance_s':{'value':.1,'source':'UNVALIDATED_INITIAL_ASSUMPTION'},'groups':{}}
    for group in model['split']:
        for cohort in ['LG','OTHER']:
            for algorithm in ['G1_legacy','G2_portrait_M0','G3_event_M0','G4_event_selected_map']:
                rr=[r for r in rows if r['split']==group and r['cohort']==cohort and r['algorithm']==algorithm and r['common_n']]
                summary['groups']['/'.join([group,cohort,algorithm])]={
                    k:float(np.mean([r[k] for r in rr])) if rr else None
                    for k in ['common_mae_cycle','common_rmse_cycle','common_p95_cycle','coverage']}
    write_json(out/'summary.json',summary)
    lines=['# E-BGPO 公共数据离线消融','',
        '真实 C 模块回放；20 人训练、7 人验证选型、7 人独立测试。测试不参与重新拟合。',
        'G1 是当前 gait_estimator.c；G2 是无事件偏移的相图 M0；G3 加事件校准；G4 使用验证集选定映射。',
        'G2 的幅值/频率归一化仍由已完成屈髋周期提供；“无校准”不表示没有事件归一化。',
        '表中误差为各被试、左右侧结果等权平均；common 是四算法共同有效且有 HS 标签的区间。覆盖率单列。',
        '所有相位量单位 cycle，乘 100 为百分点。完整逐被试结果见 error_by_subject.csv。','',
        '| 测试队列 | 算法 | 共同 MAE | 共同 RMSE | 共同 P95 | 自身覆盖率 |','|---|---|---:|---:|---:|---:|']
    for key,metrics in summary['groups'].items():
        group,cohort,algorithm=key.split('/')
        if group=='test':lines.append('| '+cohort+' | '+algorithm+' | '+' | '.join(f'{v:.4f}' if v is not None else '无数据' for v in metrics.values())+' |')
    lines += ['', '边界：公开数据不提供独立电机速度、原始反馈计数、控制时刻新鲜度或助力污染真值。这些项目没有实测结论。',
        '对侧路径目前只输出诊断支持分数，不进入事件否决；不能宣称已经降低误校准。',
        '事件精度相对于同一编码器离线峰值，存在共同传感源，不能当作独立人体接触事件准确率。',
        '本次为离线第一层实现，尚未接入固件控制任务；ESP32 RAM/时间预算与穿戴验证仍待测。']
    (out/'ablation_report.md').write_text('\n'.join(lines)+'\n')

if __name__=='__main__':main()
