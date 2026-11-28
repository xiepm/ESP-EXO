"""Standalone public-kinematics distribution plots; no hardware noise estimates."""
from pathlib import Path
import argparse,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--public',type=Path,default=Path('output/e-bgpo/public'));args=ap.parse_args()
    data=json.loads((args.public/'human_motion_statistics.json').read_text())
    if not data['complete_corpus']:raise ValueError('Full corpus required')
    panels=[('rom_deg','Hip excursion (deg)'),('period_s','Stride period (s)'),('portrait_radius','Normalized portrait radius'),
        ('trajectory_reference_distance','Distance to TRAIN reference curve'),('relative_period_difference','Bilateral relative period difference'),('hs_phase_at_flex','HS-reference phase at maximum flexion')]
    fig,axes=plt.subplots(2,3,figsize=(12,7),layout='constrained')
    colors={'train':'#3574a4','validation':'#cd803c','test':'#4c8c66'}
    for ax,(field,label) in zip(axes.flat,panels):
        limits=[]
        for group,color in colors.items():
            for side,style in [('left','-'),('right','--')]:
                s=data['cohorts'][group][side]['LG']['distributions'][field]
                if not s['n']:continue
                h=s['histogram'];edges=np.array(h['edges']);counts=np.array(h['counts']);density=counts/(counts.sum()*np.diff(edges))
                ax.stairs(density,edges,color=color,linestyle=style,label=group+' '+side,linewidth=1.4)
                limits.extend([s['quantiles']['0.01'],s['quantiles']['0.99']])
        ax.set_xlabel(label);ax.set_ylabel('Density');ax.grid(axis='y',alpha=.15)
        if limits:ax.set_xlim(min(limits),max(limits))
        ax.spines[['top','right']].set_visible(False)
    axes[0,0].legend(fontsize=8,ncol=2)
    fig.suptitle('Molinaro 2024 | 34 subjects | LG only | Public kinematics, NOT hardware calibration',fontsize=12)
    fig.savefig(args.public/'human_motion_distributions.png',dpi=180)
    fig.savefig(args.public/'human_motion_distributions.pdf')
    plt.close(fig)

if __name__=='__main__':main()
