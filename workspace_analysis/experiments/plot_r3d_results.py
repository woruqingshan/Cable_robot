"""Scientific figures from saved, independently evaluated R3-D results."""
import argparse,json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--experiment',type=Path,required=True);p.add_argument('--output-dir',type=Path,required=True);a=p.parse_args()
    if a.output_dir.exists():p.error('fresh output required')
    a.output_dir.mkdir(parents=True);d=json.loads(a.experiment.read_text());rows=d['rows'];methods=list(dict.fromkeys(r['method'] for r in rows))
    labels=['R2 weighted','R3 horizon','R3-C stage','KDL full','KDL position','TRAC full','TRAC position','Pink full','Pink position'][:len(methods)]
    fig,axes=plt.subplots(1,3,figsize=(14,6.4),layout='constrained')
    for ax,g,title in zip(axes,['known_feasible','local_perturbation','saved_vla'],['FK-witness positive controls','Local orientation perturbations','Saved genuine VLA / counterfactual q0']):
        y=np.arange(len(methods));subset=[r for r in rows if r['group']==g];n=sum(r['method']==methods[0] for r in subset)
        for offset,key,label,color in [(-.23,'strict_complete','Strict pose','#2474b5'),(0.,'task_complete','Task essential','#329e62'),(.23,'position_only_complete','Position only','#a4aab0')]:
            x=[sum(r[key] for r in subset if r['method']==m) for m in methods]
            ax.barh(y+offset,x,.22,color=color,label=label)
            for yy,xx in zip(y+offset,x):ax.text(xx+.04,yy,str(xx),va='center',fontsize=7)
        ax.set_yticks(y,labels,fontsize=8);ax.invert_yaxis();ax.set_ylim(len(methods)+1,-.6);ax.set_xlim(0,n+.8);ax.set_xticks(range(n+1));ax.set_title(title,fontsize=10);ax.set_xlabel('Complete accepted chunks / '+str(n));ax.grid(axis='x',alpha=.2)
    axes[0].legend(loc='lower right',fontsize=8)
    fig.suptitle('Nominal kinematics only — collision validation deferred; no physical execution',fontsize=12)
    fig.savefig(a.output_dir/'acceptance.png',dpi=160);plt.close(fig)
    fig,ax=plt.subplots(figsize=(10,5.8),layout='constrained');y=np.arange(len(methods));subset=[r for r in rows if r['group']=='known_feasible']
    for offset,key,label,color in [(-.17,'solver_cpu_s','Native/API CPU (TRAC includes both threads)','#d89532'),(.17,'parent_wall_s','Adapter wall incl. IPC and per-step FK','#2474b5')]:
        values=[1000*np.mean([r[key] for r in subset if r['method']==m]) for m in methods]
        ax.barh(y+offset,values,.32,label=label,color=color)
        for yy,xx in zip(y+offset,values):ax.text(xx*1.08,yy,f'{xx:.2f}',fontsize=8,va='center')
    ax.set_yticks(y,labels);ax.invert_yaxis();ax.set_xscale('log');ax.set_xlim(.2,8000);ax.set_xlabel('Mean milliseconds / complete ten-step call (4 controls)');ax.legend(fontsize=8);ax.grid(axis='x',alpha=.2)
    ax.set_title('API costs have different evaluation boundaries; startup excluded, not a real-time benchmark',fontsize=10)
    fig.savefig(a.output_dir/'costs.png',dpi=160);plt.close(fig)
    subset=[r for r in rows if r['case']=='front_roll_constraint_conflict' and r['method'] in ['moveit_kdl_full_pose','moveit_kdl_position_only','R3C_stage','pink_full_pose']]
    fig,axes=plt.subplots(1,3,figsize=(13,4),layout='constrained');x=np.arange(10)
    for r in subset:
        axes[0].plot(x,[s['orientation_rad'] for s in r['steps']],marker='.',label=r['method'])
        axes[1].plot(x,[s['task']['latch_angle_rad'] for s in r['steps']],marker='.')
        axes[2].plot(x,[s['task']['axis_angle_rad'] for s in r['steps']],marker='.')
    axes[0].axhline(.10,color='black',linestyle='--',label='strict tolerance')
    axes[1].plot(x,[np.nan,np.nan,.35,.35,.15,.15,.15,.15,.15,.15],'k--')
    axes[2].plot(x,[np.nan,np.nan,.25,.25,.10,.10,.10,.10,.10,.10],'k--')
    for ax,title in zip(axes,['Full orientation error','Latch error / stage tolerance','Insertion-axis error / stage tolerance']):
        ax.set_title(title,fontsize=10);ax.set_xlabel('action index (not time)');ax.set_ylabel('rad');ax.grid(alpha=.2)
    axes[0].legend(fontsize=7);fig.suptitle('Roll reference conflicts with latch preference; strict and task outcomes differ')
    fig.savefig(a.output_dir/'roll_tradeoff.png',dpi=160);plt.close(fig)


if __name__=='__main__':main()
