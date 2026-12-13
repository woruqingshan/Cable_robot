"""Reproduce R3-C numerical comparison figures from saved JSON (no ROS/GPU)."""
from pathlib import Path
import argparse,json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--experiment',type=Path,required=True)
p.add_argument('--summary',type=Path,required=True)
p.add_argument('--profile',type=Path,required=True)
p.add_argument('--output-dir',type=Path,required=True)
args=p.parse_args()
if args.output_dir.exists():p.error('fresh output required')
PUBLIC=args.output_dir;PUBLIC.mkdir(parents=True)
summary=json.loads(args.summary.read_text())
data=json.loads(args.experiment.read_text())
modes=['R2_weighted','R2_position_only','R3_horizon','R3_task','R3C_stage']
labels=['R2 weighted','R2 position','R3 horizon','R3 fixed','R3-C stage']
colors=['#d64b4b','#d9a400','#1e92c8','#20a05d','#a74bc7']
groups=['r3b18','tool_grid75','mixed6','roll2','obstacle2','real_vla']
titles=['Original tasks (18)','Tool grid (75)','Free approach (6)','Roll conflict (2)','Obstacles (2)','Saved VLA / counterfactual q0 (8)']
fig,axes=plt.subplots(2,3,figsize=(14,7.5),layout='constrained')
for ax,g,title in zip(axes.flat,groups,titles):
 x=np.arange(5);n=summary[g][modes[0]]['cases']
 for offset,key,alpha in [(-.19,'strict_complete',1),(.19,'stage_complete',.48)]:
  y=[summary[g][m][key] for m in modes]
  ax.bar(x+offset,y,.36,color=colors,alpha=alpha,label='Strict pose' if offset<0 else 'Stage task')
  for xx,yy in zip(x+offset,y):ax.text(xx,yy+.05,str(yy),ha='center',fontsize=8)
 ax.set_xticks(x,labels,rotation=28,ha='right',fontsize=8);ax.set_ylim(0,n*1.14);ax.set_title(title);ax.set_ylabel('Complete candidates / '+str(n));ax.grid(axis='y',alpha=.2)
axes.flat[0].legend(fontsize=8)
fig.suptitle('Nominal vendor kinematics only — every vendor collision acceptance remains NOT PASSED',fontsize=12)
fig.savefig(PUBLIC/'comparison.png',dpi=160);plt.close(fig)

cases={c['name']:c for c in data['cases']}
grid=[r for result in data['results'] for r in result['rows'] if r['group']=='tool_grid75']
dist=[-.04,-.02,0,.04,.08];yaw=[-.35,-.175,0,.175,.35]
fig,axes=plt.subplots(3,5,figsize=(13,8),layout='constrained')
for row,initial in enumerate(['near','joint3_limit','alternative']):
 for col,mode in enumerate(modes):
  a=np.zeros((5,5))
  for r in grid:
   c=cases[r['case']]
   if r['mode']==mode and c['initial']==initial:a[dist.index(c['distance_m']),yaw.index(c['yaw_rad'])]=r['stage_complete']
  ax=axes[row,col];ax.imshow(a,vmin=0,vmax=1,cmap='Greens',origin='lower',aspect='auto')
  ax.set_xticks(range(5),yaw,fontsize=7);ax.set_yticks(range(5),dist,fontsize=7)
  if row==0:ax.set_title(labels[col])
  if col==0:ax.set_ylabel(initial+'\ndistance offset (m)')
  if row==2:ax.set_xlabel('port yaw (rad)')
  for y,x in np.argwhere(a):ax.text(x,y,'PASS',ha='center',va='center',fontsize=6,color='white')
fig.suptitle('Synthetic stage task, including optimizer termination; green is kinematic acceptance only')
fig.savefig(PUBLIC/'workspace_grid.png',dpi=160);plt.close(fig)

profile=json.loads(args.profile.read_text())
fig,ax=plt.subplots(figsize=(7,4),layout='constrained');x=np.arange(2)
for offset,key,title in [(-.18,'original_cpu_s','Uncached'),(.18,'cached_cpu_s','Cached invariant metrics')]:
 values=[[r[key] for r in c['repetitions']] for c in profile['vendor_solver_equivalence']]
 ax.bar(x+offset,[np.mean(a) for a in values],.34,yerr=[np.std(a) for a in values],label=title)
ax.set_xticks(x,['Axial (3 repeats)','Free approach (3 repeats)']);ax.set_ylabel('Process CPU seconds');ax.legend();ax.set_title('Same optimizer, identical q and acceptance; implementation cost only')
fig.savefig(PUBLIC/'cache_equivalence.png',dpi=160);plt.close(fig)
