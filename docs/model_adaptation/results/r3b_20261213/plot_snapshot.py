from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
out=Path('work/r3b_figures');out.mkdir(exist_ok=True)
d=json.loads(Path('work/r3b_experiment/experiment.json').read_text())
modes=['R2_weighted','R2_position_only','R3_horizon','R3_task']
labels=['R2 weighted','R2 position','R3 horizon','R3 task']
colors=['#bc4749','#dda15e','#277da8','#2a9d8f']
rows=[[r for r in d['rows'] if r['stage']=='B2' and r['mode']==m] for m in modes]
fig,axes=plt.subplots(2,2,figsize=(12,8),constrained_layout=True)
x=np.arange(4)
strict=[sum(r['strict_complete'] for r in s) for s in rows]
pos=[sum(all(z['position_m']<=.005 for z in r['steps']) for r in s) for s in rows]
axes[0,0].bar(x-.18,strict,.36,label='Strict complete (solver acceptance required)',color=colors)
axes[0,0].bar(x+.18,pos,.36,label='Geometric position only; ignores orientation',color=colors,alpha=.35)
for i,v in enumerate(strict):axes[0,0].text(i-.18,v+.3,str(v),ha='center')
axes[0,0].set_ylim(0,21);axes[0,0].set_ylabel('Configurations / 18');axes[0,0].legend(fontsize=8)
axes[0,0].set_title('Synthetic IDC: fixed 5 mm / 0.10 rad thresholds')
axes[0,1].boxplot([[r['position_max_m']*1000 for r in s] for s in rows],labels=labels)
axes[0,1].axhline(5,color='#bc4749',linestyle='--',label='5 mm');axes[0,1].set_yscale('log')
axes[0,1].set_title('Maximum per-step position residual');axes[0,1].set_ylabel('mm, logarithmic');axes[0,1].legend()
axes[1,0].boxplot([[r['elapsed_s'] for r in s] for s in rows],labels=labels)
axes[1,0].set_yscale('log');axes[1,0].set_ylabel('seconds, logarithmic')
axes[1,0].set_title('Exploratory single-run CPU times')
mat=np.zeros((3,3))
case_by={c['name']:c for c in d['cases']}
for r in rows[2]:
 c=case_by[r['case']]
 i=[-.35,0,.35].index(c['yaw_rad']);j=[-.04,0,.08].index(c['distance_offset_m'])
 mat[i,j]+=r['strict_complete']
axes[1,1].imshow(mat,vmin=0,vmax=2,cmap='YlGnBu')
for i in range(3):
 for j in range(3):axes[1,1].text(j,i,f'{int(mat[i,j])}/2',ha='center',va='center',color='white' if mat[i,j]>1 else '#19334a',fontsize=14)
axes[1,1].set_xticks(range(3),['-40','0','+80']);axes[1,1].set_yticks(range(3),['-20.1','0','+20.1'])
axes[1,1].set_xlabel('Port displacement along nominal axis, mm');axes[1,1].set_ylabel('Port yaw, degrees')
axes[1,1].set_title('R3 horizon strict complete / two initial states')
for ax in [axes[0,0],axes[0,1],axes[1,0]]:
 if ax is axes[0,0]:ax.set_xticks(x,labels)
 ax.grid(axis='y',alpha=.2)
fig.suptitle('R3-B | real vendor kinematics, SYNTHETIC_TASK_REFERENCE\nKinematic candidates only; collision acceptance NOT obtained',fontsize=13)
fig.savefig(out/'comparison.png',dpi=170)
fig.savefig(out/'comparison.svg')
plt.close(fig)
print(out)
