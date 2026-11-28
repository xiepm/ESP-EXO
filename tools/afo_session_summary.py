"""Summarize raw telemetry and already-built offline comparisons; no device I/O."""
import argparse
import collections
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

ap = argparse.ArgumentParser(description=__doc__)
ap.add_argument("recording", type=Path, help="CSV export, paired JSONL alongside it")
ap.add_argument("results", type=Path, help="Directory containing baseline/continuous comparisons")
args = ap.parse_args()
out = args.results
def read(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))
rows = read(args.recording)
objects = [json.loads(s) for s in args.recording.with_suffix(".jsonl").read_text(encoding="utf-8-sig").splitlines() if s.strip()]
t = np.array([float(r["timestampMs"]) for r in rows]); t = (t-t[0])/1000
summary = {"samples":len(rows),"duration_s":float(t[-1]),
    "sha256":{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [args.recording,args.recording.with_suffix('.jsonl')]},
    "jsonl_types":dict(collections.Counter(o["type"] for o in objects)),
    "state_counts":dict(collections.Counter(r["assistUnavailableReason"] for r in rows)),
    "user_annotation":"原地抬腿，然后停住；没有已知的停腿时间；没有独立腿部/接触传感器。",
    "limitations":["10 Hz BLE is not the original 100 Hz control stream",
        "Applied torque is a command, not measured human interaction torque",
        "Passive plant is a sensitivity experiment, not an identified wearer model"],"sides":{}}
font = Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
if font.exists():
    font_manager.fontManager.addfont(str(font))
    plt.rcParams['font.family'] = font_manager.FontProperties(fname=str(font)).get_name()
plt.rcParams['axes.unicode_minus'] = False
fig, ax = plt.subplots(3,2,figsize=(13,9),sharex=True,layout='constrained')
for i,(side,label) in enumerate([('left','左侧'),('right','右侧')]):
    a = lambda key: np.array([float(r[side+key]) if r[side+key] else np.nan for r in rows])
    q,v,tau = a('PositionDeg'),a('VelocityDegS'),a('AppliedTorqueNm')
    nonzero = np.flatnonzero(abs(tau)>.01)
    summary['sides'][side] = dict(nonzero_command_samples=int(len(nonzero)),
        position_range_deg=[float(np.nanmin(q)),float(np.nanmax(q))],
        velocity_range_deg_s=[float(np.nanmin(v)),float(np.nanmax(v))],
        command_range_nm=[float(np.nanmin(tau)),float(np.nanmax(tau))],
        overspeed_samples=int(np.sum(abs(v)>400)),missing_motor_torque_samples=int(np.isnan(a('MotorTorqueNm')).sum()),
        first_command_s=float(t[nonzero[0]]),last_command_s=float(t[nonzero[-1]]))
    ax[0,i].plot(t,q,color='#1c7189');ax[0,i].set_title(label+'电机反馈（不等于人体角度）')
    ax[1,i].plot(t,v,color='#1c7189');ax[1,i].axhline(400,color='#c1473d',ls='--');ax[1,i].axhline(-400,color='#c1473d',ls='--')
    ax[2,i].plot(t,tau,color='#a56814');ax[2,i].set_xlabel('记录起点后的时间 / s')
    for j,unit in enumerate(['角度 / °','速度 / °/s','已发送助力增量 / N·m']):
        ax[j,i].set_ylabel(unit);ax[j,i].grid(alpha=.2)
fig.suptitle('0.11.23 实际记录：388 个 BLE 时刻；停腿时刻未知，不标注推测的“真实步态”')
fig.savefig(out/'recording_overview.png',dpi=160);plt.close(fig)
fig,ax = plt.subplots(2,1,figsize=(10,7),sharex=True,layout='constrained')
summary['sinusoid']={}
for name,label,color in [('baseline','0.11.23','#8a8d91'),('continuous','连续助力候选','#087e8b')]:
    trace = [r for r in read(out/(name+'_sine_trace.csv')) if r['side']=='0']
    cycle = trace[1000:1100]
    ms = np.arange(100)*10
    tau = np.array([float(r['torque']) for r in cycle]);phase=np.array([float(r['phase']) for r in cycle])
    onset = int(np.flatnonzero(tau<-.1)[0])*10
    summary['sinusoid'][name] = {'extension_onset_ms_after_peak':onset,
        'criterion':'1 Hz, 40 deg peak-to-peak, 15 Nm ceiling, steady cycle, first extension command below -0.1 Nm'}
    ax[0].plot(ms,phase*100,label=label,color=color);ax[1].plot(ms,tau,label=f'{label}：伸髋进入 {onset} ms',color=color)
ax[0].set_ylabel('运动相位 / %');ax[1].set_ylabel('模拟命令 / N·m');ax[1].set_xlabel('屈髋峰值后的时间 / ms')
for a in ax:a.grid(alpha=.2);a.legend()
fig.suptitle('同一输入的算法时序对照（非人体舒适度测量）')
fig.savefig(out/'continuous_timing.png',dpi=160);plt.close(fig)
summary['passive_plant']={}
for name in ['baseline','continuous']:
    plants=read(out/('plant_'+name+'.csv'))
    summary['passive_plant'][name]={'cases':len(plants),
        'late_positive_work_cases':sum(float(r['late_work_j'])>.001 for r in plants),
        'maximum_late_work_j':max(float(r['late_work_j']) for r in plants),
        'criterion':'Positive commanded work >0.001 J during 10–20 s after prescribed motion stops; illustrative spring/damper/inertia models'}
(out/'analysis_summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(summary,ensure_ascii=False,indent=2))
