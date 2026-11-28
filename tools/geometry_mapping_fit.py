"""Fit train-only M0/LUT and choose on validation; test subjects never read here."""
from __future__ import annotations
import argparse,json,csv
from pathlib import Path
import numpy as np
from geometry_common import write_json,sha256,wrap,circular_metrics,reference_at
from geometry_native import build,SOURCES,ROOT,FINGERPRINT_FILES

RULE={'source':'UNVALIDATED_INITIAL_ASSUMPTION','candidate_node_counts':[17,33],
      'minimum_validation_mae_gain_cycle':.005,'minimum_coverage_fraction_of_M0':.90,'max_bin_target_p95_p05_cycle':.25,
      'fit_cohort':'LG','validation_score':'mean_of_subject_MAE_on_common_valid_samples',
      'test_use':'final_evaluation_only; never refit from test outcomes'}


def isotonic(y,w):
    blocks=[]
    for i,(v,weight) in enumerate(zip(y,w)):
        blocks.append([i,i+1,float(v),float(weight)])
        while len(blocks)>1 and blocks[-2][2]>blocks[-1][2]:
            b=blocks.pop();a=blocks.pop();mass=a[3]+b[3]
            blocks.append([a[0],b[1],(a[2]*a[3]+b[2]*b[3])/mass,mass])
    out=np.empty(len(y))
    for a,b,v,_ in blocks:out[a:b]=v
    return out


def fit_lut(x,reference,count):
    nodes=np.linspace(0,1,count);target=x+wrap(reference-x)
    values=[];weights=[];quality=[]
    for j in range(count):
        mask=abs(x-nodes[j])<=.5/(count-1)
        yy=target[mask]
        span=float(np.quantile(yy,.95)-np.quantile(yy,.05)) if len(yy) else None
        ambiguous=span is not None and span>RULE['max_bin_target_p95_p05_cycle']
        quality.append({'node':float(nodes[j]),'n':int(mask.sum()),'target_p95_p05':span,'ambiguous':ambiguous})
        values.append(float(np.median(yy)) if len(yy) and not ambiguous else float(nodes[j]))
        weights.append(len(yy) if len(yy) and not ambiguous else 1.)
    values=np.clip(values,0,1);values[0]=0;values[-1]=1
    weights[0]=weights[-1]=1e12
    fitted=isotonic(values,weights);fitted[0]=0;fitted[-1]=1
    # Ambiguous bins remain explicit evidence, never hidden by monotone sorting.
    return fitted,quality


def trials(cache,subjects):
    for subject in subjects:
        for path in sorted((cache/subject).glob('*.npz')):
            yield subject,path


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--public',type=Path,default=Path('output/e-bgpo/public'))
    ap.add_argument('--output',type=Path,default=Path('output/e-bgpo/model'))
    args=ap.parse_args();out=args.output;out.mkdir(parents=True,exist_ok=True)
    stats=json.loads((args.public/'human_motion_statistics.json').read_text())
    if not stats['complete_corpus']:raise ValueError('Final fitting requires all 34 verified subjects')
    split=stats['split'];cache=args.public/'cache';native=build(out/'native')
    write_json(out/'selection_rule.json',RULE)
    training=[[],[]];targets=[[],[]]
    for subject,path in trials(cache,split['train']):
        if not path.stem.startswith('LG_'):continue
        z=np.load(path);r=native.run(z['t'],z['q'],z['dataset_velocity'],calibrate=False)
        for side in range(2):
            reference=reference_at(z['t'],z['reference'][:,side],r[:,side,18])
            mask=np.isfinite(r[:,side,0])&np.isfinite(reference)
            training[side].append(r[mask,side,0]);targets[side].append(reference[mask])
    training=[np.concatenate(x) for x in training];targets=[np.concatenate(x) for x in targets]
    origin=[]
    for x,y in zip(training,targets):
        d=wrap(y-x);center=np.angle(np.mean(np.exp(2j*np.pi*d)))/(2*np.pi)
        origin.append(float(center+np.median(wrap(d-center))))
    candidates={0:None};quality={};supports={0:None}
    for count in RULE['candidate_node_counts']:
        fit=[fit_lut((training[s]+origin[s])%1,targets[s],count) for s in range(2)]
        candidates[count]=np.array([v[0] for v in fit]);quality[count]=[v[1] for v in fit]
        supports[count]=[[not b['ambiguous'] and b['n']>0 for b in side] for side in quality[count]]
    # Use actual corrected C output for selection, with one common evaluation mask.
    errors={c:{} for c in candidates};counts={c:0 for c in candidates};own_counts={c:0 for c in candidates}
    for subject,path in trials(cache,split['validation']):
        if not path.stem.startswith('LG_'):continue
        z=np.load(path);rawruns={c:native.run(z['t'],z['q'],z['dataset_velocity'],origin,table,support=supports[c]) for c,table in candidates.items()}
        runs={c:r[:,:,2] for c,r in rawruns.items()}
        reference=np.column_stack([reference_at(z['t'],z['reference'][:,s],rawruns[0][:,s,18]) for s in range(2)])
        common=np.isfinite(reference)
        for c,r in runs.items():
            own_counts[c]+=int((np.isfinite(r)&np.isfinite(reference)).sum())
            common&=np.isfinite(r)
        for c,r in runs.items():
            errors[c].setdefault(subject,[]).extend(np.abs(wrap(r[common]-reference[common])).tolist());counts[c]+=int(common.sum())
    scores={c:float(np.mean([np.mean(v) for v in groups.values() if v])) for c,groups in errors.items()}
    best=min(scores,key=scores.get)
    eligible=[c for c in scores if own_counts[c]>=own_counts[0]*RULE['minimum_coverage_fraction_of_M0']]
    best=min(eligible,key=scores.get)
    selected=best if scores[0]-scores[best]>=RULE['minimum_validation_mae_gain_cycle'] else 0
    model={'schema':1,'scope':'public_human_motion_only','source':'PUBLIC_DATA_STATISTIC','status':'OFFLINE_ONLY',
        'not_hardware_calibration':True,'origin_offset_cycle':origin,'selected_node_count':selected,
        'selected_lut':candidates[selected].tolist() if selected else None,
        'selected_support':supports[selected],'candidate_support':supports,'validation_own_valid_samples':own_counts,
        'candidates':{str(c):v.tolist() if v is not None else None for c,v in candidates.items()},
        'validation_subject_balanced_MAE_cycle':scores,'validation_common_samples':counts,'rule':RULE,
        'bin_quality':quality,'split':split,'source_sha256':{p:sha256(ROOT/p) for p in FINGERPRINT_FILES},
        'input_statistics_sha256':sha256(args.public/'human_motion_statistics.json')}
    write_json(out/'geometry_mapping.json',model)
    for side,name in enumerate(['left','right']):
        with (out/f'mapping_{name}.csv').open('w',newline='') as f:
            w=csv.writer(f);w.writerow(['input_after_M0_cycle','output_cycle','M0_origin_offset_cycle'])
            ys=candidates[selected][side] if selected else [0.,1.]
            for x,y in zip(np.linspace(0,1,len(ys)),ys):w.writerow([x,y,origin[side]])
    text=['# 映射质量报告','',f'训练 20 人；验证 7 人；此工具不读取测试 7 人文件。',
          f'M0 零点偏移（左/右 cycle）：{origin}。',f'验证集按被试平均 MAE：{scores}。',
          f'固定最低改善门槛 0.005 cycle，最低覆盖率为M0的90%；选择节点数：{selected}（0 表示 M0）。',
          f'各候选自身有效样本数：{own_counts}。',
          '候选复杂度、门槛本身属于尚未验证的工程假设；拟合值属于公开数据统计。',
          '非单值分箱标记 ambiguous，未直接强制拟合其标签；详见 JSON bin_quality。',
          '独立测试结果见 replay/ablation_report.md，不能据测试重新选型。']
    (out/'quality_report.md').write_text('\n'.join(text)+'\n');print('SELECTED',selected,scores,flush=True)

if __name__=='__main__':main()
