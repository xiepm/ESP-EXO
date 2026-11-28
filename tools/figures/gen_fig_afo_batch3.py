"""Reproducible numeric figures; invalid values remain gaps (never connect them)."""
import argparse
import json
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from afo_validation import C

COLORS=['#0072B2','#D55E00','#009E73','#CC79A7','#E69F00']
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'legend.fontsize':8,
    'legend.frameon':False,'axes.spines.top':False,'axes.spines.right':False,
    'axes.grid':True,'grid.alpha':.15,'pdf.fonttype':42,'savefig.dpi':300})

def save(fig,path):
    fig.savefig(path.with_suffix('.pdf'),bbox_inches='tight')
    fig.savefig(path.with_suffix('.png'),bbox_inches='tight',dpi=300)
    plt.close(fig)

def trace(path,out):
    with np.load(path) as d:
        t=d['t']-d['t'][0];q=d['q'];r=d['result'];ref=d['reference_hz']
    fig,axes=plt.subplots(4,1,figsize=(10,8),sharex=True,layout='constrained')
    for s,style in [(0,'-'),(1,'--')]:
        z=r[:,s];suffix='L' if s==0 else 'R'
        axes[0].plot(t,q[:,s],style,color=COLORS[s],lw=.8,label=f'angle {suffix}')
        # Available, acquiring estimates are thin grey; valid values are explicit overlays.
        axes[1].plot(t,z[:,C['afo_hz']],style,color='#aaa',lw=.6,label='AFO available (not validity)' if s==0 else None)
        axes[1].plot(t,np.where(z[:,C['afo_valid']],z[:,C['afo_hz']],np.nan),style,color=COLORS[1],lw=1,label=f'AFO valid {suffix}')
        axes[1].plot(t,np.where(z[:,C['main_valid']],z[:,C['main_hz']],np.nan),style,color=COLORS[0],lw=1,label=f'main valid {suffix}')
        if np.isfinite(ref[:,s]).any():axes[1].plot(t,ref[:,s],style,color=COLORS[2],lw=.7,label=f'offline reference {suffix}')
        axes[2].plot(t,z[:,C['residual_rms']],style,color=COLORS[s],lw=.8,label=f'EMA RMS {suffix}')
        axes[3].step(t,z[:,C['state']]+s*.08,where='post',linestyle=style,color=COLORS[s],lw=.8,label=suffix)
    af=path.with_name(path.stem+'_activity.npz')
    if af.exists():
        with np.load(af) as d:active=d['active'].any(axis=1)
        axes[0].fill_between(t,0,1,where=active,transform=axes[0].get_xaxis_transform(),
            color='#009E73',alpha=.12,label='task-active flag (not turn direction)')
    axes[0].set_title(path.stem+' — full trial, including acquisition and gaps')
    for ax,label in zip(axes,['Hip angle (deg)','Stride frequency (Hz)','Residual RMS (deg)','AFO lifecycle']):
        ax.set_ylabel(label);ax.legend(loc='upper right',ncol=3)
    axes[3].set_yticks(range(5),['no data','acquiring','tracking','lost','stopped'])
    axes[-1].set_xlabel('Time from first retained source frame (s)')
    save(fig,out/('trace_'+path.stem))

def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('batch',type=Path)
    a=ap.parse_args();out=a.batch/'figures';out.mkdir(parents=True,exist_ok=True)
    summaries=json.loads((a.batch/'evaluation/summary.json').read_text())
    cohorts=['LG','RA','RD','SA','SD','TR','TRA','TRB','ST','tempo_change_proxy','amplitude_asymmetry_proxy']
    rows=[next(x for x in summaries if x['dataset']=='molinaro34' and x['cohort']==c) for c in cohorts]
    labels=['Level','Ramp up','Ramp down','Stairs up','Stairs down','Start/stop','Start','Stop','Stand','Tempo proxy','Asym. proxy']
    x=np.arange(len(rows));fig,axes=plt.subplots(2,1,figsize=(11,7),layout='constrained',sharex=True)
    for offset,key,color,label in [(-.18,'main',COLORS[0],'Current estimator'),(.18,'afo',COLORS[1],'Auxiliary AFO')]:
        axes[0].bar(x+offset,[100*r[key+'_valid_coverage'] for r in rows],.34,color=color,label=label)
        # Empty comparisons stay missing, not zero error.
        axes[1].bar(x+offset,[r[key+'_common_mae_hz'] if r[key+'_common_mae_hz'] is not None else np.nan for r in rows],.34,color=color,label=label)
    axes[0].set_ylabel('Valid coverage (%)');axes[0].set_ylim(0,100);axes[0].legend()
    axes[0].set_title('Frozen parameters / 34 subjects / 5,364 trials — subject means, cold start included')
    axes[1].set_ylabel('Common-support frequency MAE (Hz)')
    axes[1].set_xticks(x,labels,rotation=25,ha='right')
    axes[1].text(.01,.97,'Blank = no shared valid reference. Proxy cohorts overlap task cohorts.',transform=axes[1].transAxes,va='top',fontsize=8)
    save(fig,out/'cohort_comparison')
    for path in sorted((a.batch/'evaluation/traces').glob('*.npz')):trace(path,out)
    # First subject by fixed lexical order, one full record per task (not best-case selection).
    for path in sorted((a.batch/'task-evaluation/traces').glob('BT18_*.npz')):
        if not path.stem.endswith('_activity'):trace(path,out)

if __name__=='__main__':main()
