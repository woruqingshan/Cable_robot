"""Offline P22 task screen. No actuator interface. Run from repository root."""
import itertools
import json
from pathlib import Path

import cv2
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from deployment.local.analyze_phase12_drift import rig
from deployment.local.phase16g2_geometry import links, body_bounds
from deployment.local.phase1_adapter import NAMES, URDF
from workspace_analysis.geometry.se3 import Pose
from workspace_analysis.robot.root_frame import root_mount
from workspace_analysis.scene.frames import FrameGraph, Frame
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK

D = Path('docs/real_operation/experiments/phase17a')


def save(name, data):
    (D/name).write_text(json.dumps(data, indent=1, allow_nan=False,
                                   default=lambda x:x.tolist())+'\n')


def setup():
    global c, tr, ik, L, M, F, origin, table, tcp, tol, cameras, hand, offsets
    c = json.loads((D/'config.json').read_text())
    cameras = json.loads((D/'cameras.json').read_text())
    hand = np.array(json.loads((D/'handeye.json').read_text())['T_parent_child'])
    tr = rig()
    chain = {s.name:np.array(s.xyz)*1000 for s in tr.ik.model.chain}
    origin = chain['joint1']+chain['joint2']
    L, M = chain['joint3'][2], chain['joint4'][2]
    spec = yaml.safe_load(Path('workspace_analysis/config/tasks/p22_research_v0.yaml').read_text())
    tol = spec['tolerances']
    tcp = Pose((0,0,c['tip_extension']/1000),spec['tcp']['T_ee_tcp']['quaternion_xyzw']).matrix()
    F = chain['servo_joint2'][2]+chain['end_effector_joint'][2]+c['tip_extension']
    ik = ReferencePoseIK(tr.ik.model, fk=tr.ik.fk, T_ee_tcp=tcp)
    root,T=root_mount(tr.ik.model)
    assert root=='base_footprint'
    table = -(c['measured_J2_above_table'] or (T[2,3]*1000+origin[2]))
    offsets = sorted(set([0,10,20,50,c['approach'],-c['insertion']] +
                         list(range(-c['insertion'],c['approach'],c['path_step']))),reverse=True)
    return chain


def grid(x,y,z,step):
    return np.array(np.meshgrid(*[np.arange(a,b+1,step) for a,b in (x,y,z)],
                                indexing='ij')).reshape(3,-1).T


def seeds(points, pitch, sign, length):
    # Planar seed accelerator specific to the hash-locked parallel J2..4 axes.
    x,y,z = points.T
    yaw = np.arctan2(y,x)
    u = np.hypot(x,y)-length*np.sin(pitch)
    v = z-length*np.cos(pitch)
    cosine = (u*u+v*v-L*L-M*M)/(2*L*M)
    elbow = sign*np.arccos(np.clip(cosine,-1,1))
    shoulder = np.arctan2(u,v)-np.arctan2(M*np.sin(elbow),L+M*np.cos(elbow))
    wrap = lambda a: (a+np.pi)%(2*np.pi)-np.pi
    q = np.stack([-yaw,wrap(shoulder),elbow,wrap(pitch-shoulder-elbow),yaw*0],1)
    limits = tr.a.limits
    margin = np.minimum(q-limits[:,0],limits[:,1]-q).min(1)
    margin[np.abs(cosine)>1+1e-10] = -1
    return q,margin


def free_position(points):
    good = np.zeros(len(points),bool)
    for deg in range(-180,180,5):
        for sign in (1,-1):
            i = np.where(~good)[0]
            good[i] = seeds(points[i],np.deg2rad(deg),sign,F)[1]>=0
    return good

def branch(points, sign, length):
    sequence, margins = [], []
    for d in offsets:
        a = points-[d,0,0]
        q,m = seeds(a,np.pi/2,sign,length)
        m[np.abs(np.rad2deg(q[:,0]))>tol['insertion_axis_deg']] = -1
        sequence.append(q)
        margins.append(m)
    q = np.stack(sequence,1)
    steps = np.rad2deg(abs(np.diff(q,axis=1))).max((1,2))
    m = np.min(margins,axis=0)
    m[steps>c['max_step_deg']] = -1
    return q,m,np.array(margins)[offsets.index(0)]>=0


def screen(points, length):
    qa,ma,a = branch(points,1,length)
    qb,mb,b = branch(points,-1,length)
    return np.where((ma>=mb)[:,None,None],qa,qb), np.maximum(ma,mb), a|b


def encode(q):
    return tr.a.encode(q,names=NAMES,units='absolute_rad',model_sha=URDF)


def jac(q):
    # KDL central differences. Scale angular rows by 100 mm for conditioning.
    delta = np.eye(5)*1e-5
    T = ik.tcp(q)
    diff = np.array([(ik.tcp(q+h)-ik.tcp(q-h))/2e-5 for h in delta])
    skew = diff[:,:3,:3]@T[:3,:3].T
    w = skew[:,[2,0,1],[1,2,0]]
    return np.c_[diff[:,:3,3]*1000,w*100].T


def eval_paths(points,qs,margins):
    rows=[]
    for i in np.flatnonzero(margins>=0):
        q=qs[i]
        try:
            p=encode(q)
        except ValueError as exc:
            if str(exc) != "URDF limit":
                raise
            continue
        actual=tr.a.decode(p)
        transforms=np.array([ik.tcp(r) for r in actual])
        expected=points[i]+origin-np.outer(offsets,[1,0,0])
        mm=np.linalg.norm(transforms[:,:3,3]*1000-expected,axis=1)
        deg=np.degrees(np.arccos(np.clip(transforms[:,[0,2],[0,2]],-1,1)))
        if mm.max()>tol['position_m']*1000 or (deg>[tol['insertion_axis_deg'],tol['key_axis_deg']]).any():
            continue
        J=jac(actual[offsets.index(0)])
        risk=np.linalg.norm(J[:3]*(tr.a.scale*c['residual_pulse']))
        margin=np.rad2deg(margins[i])
        # Dimensionless preference for clearance, dexterity and low error.
        cond=np.linalg.cond(J)
        if not np.isfinite(cond):
            continue
        score=margin/30-risk/10-np.log(cond)/4
        rows.append(dict(i=int(i),port=points[i],margin_deg=margin,j3_min=p[:,2].min(),
                         condition=cond,rss_mm=risk,score=score,pulse=p,rad=actual,
                         pos_mm=mm.max(),axis_deg=deg[:,0].max(),key_deg=deg[:,1].max()))
    return sorted(rows,key=lambda r:-r['score'])


def run_grid(points,tag):
    q,m,pose=screen(points,F)
    position=free_position(points)|pose
    rows=eval_paths(points,q,m)
    data=np.full((len(points),9),np.nan)
    data[:,:3]=points
    data[:,3:7]=np.c_[position,pose,m>=0,np.zeros(len(m))]
    for r in rows:
        data[r['i'],6:]=[1,r['margin_deg'],r['rss_mm']]
    np.savetxt(D/(tag+'.csv'),data,delimiter=',',fmt='%.5g',comments='',
               header='x,y,z,position,pose,path,quantized,margin_deg,rss_mm')
    print(tag,len(points),data[:,3:7].sum(0),flush=True)
    return data,rows

def project(name,xyz,R,eye):
    cam=cameras[name]
    local=(np.asarray(xyz)-eye)@R
    uv=cv2.projectPoints(local.astype(float),np.zeros(3),np.zeros(3),
                          np.array(cam['k']).reshape(3,3),np.array(cam['d']))[0].reshape(-1,2)
    margins=np.minimum(uv,[cam['w']-1,cam['h']-1]-uv).min(1)
    return uv,np.where(local[:,2]>0,margins,-1e6)


def observation(port,ps):
    frames=[]
    worst=[]
    world=[]
    for p in ps:
        loc=links(tr,p)
        R=loc.pop('R4')
        joints=np.array([loc[k] for k in ('link1','link2','link3','link4','link5','end_effector_link')])-origin
        eye=joints[3]+R@(hand[:3,3]*1000)
        wrist_R=R@hand[:3,:3]
        uv,edge=project('wrist',[port],wrist_R,eye)
        tip=ik.tcp(tr.q(p))[:3,3]*1000-origin
        frames.append(dict(chain=joints,tip=tip,eye=eye,R=wrist_R,port_uv=uv[0]))
        worst.append(edge[0])
        world.extend([*joints,eye,tip,(joints[-1]+tip)/2])
        # Hypothetical upward offset, camera-facing panel yawed toward operator.
        for y,z in itertools.product((-1,1),repeat=2):
            world.append(eye+[0,y*c['tag_side']/2,c['tag_above_camera']+z*c['tag_side']/2])
    for y,z in itertools.product((-1,1),repeat=2):
        world.append(port+[0,y*c['panel_half_width'],z*c['panel_half_height']])
    aim=port*np.array([.83,1,.80])
    best=None
    for distance,el,az in itertools.product(c['distances'],c['elevations'],c['azimuths']):
        e,a=np.deg2rad([el,az])
        front=np.array([np.cos(e)*np.cos(a),np.cos(e)*np.sin(a),-np.sin(e)])
        eye=port-distance*front
        forward=aim-eye
        forward/=np.linalg.norm(forward)
        tilt=-np.degrees(np.arcsin(forward[2]))
        side=np.degrees(np.arctan2(forward[1],forward[0]))
        if not (30<=tilt<=50 and 25<=abs(side)<=45):
            continue
        right=np.cross(forward,[0,0,1])
        right/=np.linalg.norm(right)
        R=np.column_stack([right,np.cross(forward,right),forward])
        uv,edge=project('env',world,R,eye)
        # Prefer image border clearance, then shorter distance.
        score=edge.min()-.05*(distance-350)
        if best is None or score>best['score']:
            best=dict(score=score,eye=eye,aim=aim,R=R,distance=distance,elevation=el,
                      azimuth=az,optical_down=tilt,optical_side=side,edge_px=edge.min(),coverage=float((edge>=0).mean()))
    return dict(frames=frames,env=best,wrist_min_edge=min(worst))


def perturb(q):
    T=ik.tcp(q)
    scenarios=np.r_[np.eye(5)[:4],np.array([list(s)+[0] for s in itertools.product([-1,1],repeat=4)])]
    out=[]
    for a in scenarios:
        dp=a*c['residual_pulse']
        test=q+tr.a.scale*dp
        if np.any(abs(test)>tr.a.limits[:,1]):
            return None
        b=ik.tcp(test)
        d=(b[:3,3]-T[:3,3])*1000
        angle=Rotation.from_matrix(b[:3,:3]@T[:3,:3].T).magnitude()
        out.append(dict(delta=dp,axial=d[0],lateral=np.linalg.norm(d[1:]),
                        norm=np.linalg.norm(d),angle_deg=np.degrees(angle)))
    return out

def verify(row):
    port=row['port']
    graph=FrameGraph((Frame('port','base_link',Pose((port+origin)/1000,(0,0,0,1))),))
    target=graph.resolve('base_link','port')
    q=row['rad']
    p=row['pulse']
    # Recheck both directions with the existing numerical solver; count solutions
    # from both planar elbow branches at the approach.
    sols=[]
    for sign in (1,-1):
        seed,m=seeds((port-[offsets[0],0,0])[None,:],np.pi/2,sign,F)
        trial=target.copy()
        trial[0,3]-=offsets[0]/1000
        result=ik.solve(trial,np.clip(seed[0],*tr.a.limits.T))
        sols.append(result.accepted)
    if not any(sols):
        return False
    previous=q[0]
    for i in list(range(len(p)))+list(reversed(range(len(p)))):
        trial=target.copy()
        trial[0,3]-=offsets[i]/1000
        result=ik.solve(trial,previous)
        if np.max(np.abs(np.array(result.q_rad)-q[i]))>np.deg2rad(c['max_step_deg']):
            return False
        previous=result.q_rad
        if not result.accepted:
            return False
    # Densify the reviewed path including the same samples in reverse.
    dense=np.rint(np.concatenate([np.linspace(a,b,6) for a,b in zip(p,p[1:])])).astype(int)
    bounds=body_bounds(tr,p[0],p[-1],samples=dense)
    clearance=np.array([np.inf]*3)
    for name,box in bounds.items():
        xyz=np.array(box)-origin[:,None]
        clearance[0]=min(clearance[0],xyz[2,0]-table)
        clearance[1]=min(clearance[1],port[0]-xyz[0,1])
        if xyz[0,0]<c['chassis_front_from_J1'] and xyz[1,0]<c['chassis_half_width'] and xyz[1,1]>-c['chassis_half_width']:
            clearance[2]=min(clearance[2],xyz[2,0]-c['chassis_top_relative_J2'])
    if clearance.min()<=0:
        print('mesh reject',port,clearance,flush=True)
        return False
    obs=observation(port,p)
    risks=[perturb(v) for v in q]
    if any(r is None for r in risks):
        return False
    row.update(obs,clearance=clearance,solver_seeds=sols,
               J=jac(q[offsets.index(0)]),worst_condition=max(np.linalg.cond(jac(v)) for v in q),
               sensitivity=risks[offsets.index(0)],worst_lateral=max(
                   v['lateral'] for r in risks for v in r),table_height=port[2]-table,
               offsets=offsets,pre=port-[50,0,0])
    return True


def search():
    chain=setup()
    data,rows=run_grid(grid(c['x_from_J1'],c['y'],c['z_from_J2'],c['coarse']),'coarse')
    best=rows[0]['port']
    lim=lambda k,a,r:[max(c[k][0],a-r),min(c[k][1],a+r)]
    pts=grid(lim('x_from_J1',best[0],50),lim('y',0,15),lim('z_from_J2',best[2],40),c['fine'])
    _,fine=run_grid(pts,'fine')
    winners=[]
    for row in sorted(rows+fine,key=lambda r:-r['score']):
        if row['port'][1] or any(np.linalg.norm(row['port']-w['port'])<15 for w in winners):
            continue
        print('checking',row['port'],flush=True)
        if verify(row):
            winners.append(row)
            save('layouts.json',dict(geometry=chain,origin=origin,layouts=winners))
        if len(winners)==5:
            break
    assert len(winners)==5
    low=[r for r in rows if r['port'][2]<=170 and r['port'][1]==0]
    for row in low:
        if verify(row):
            save('lower.json',row)
            break


if __name__=='__main__':
    search()
