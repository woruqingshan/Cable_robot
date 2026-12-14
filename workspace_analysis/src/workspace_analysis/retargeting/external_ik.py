"""Thin, offline stdio calls to upstream IK. Independent FK remains PyKDL.

No optimization algorithm or target projection is implemented here. Native
failure codes and unavailable capabilities are preserved explicitly.
"""
from hashlib import sha256
import json,os,selectors,signal,subprocess,time
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from ..geometry.se3 import validate_transform
from .reference_ik import ReferencePoseIK


def tcp_description(model,T_ee_tcp):
    tool=validate_transform(T_ee_tcp)
    root=ET.fromstring(model.urdf_xml)
    if root.find("link[@name='r3d_tcp']") is not None:raise ValueError('reserved TCP frame already exists')
    before=[ET.tostring(e) for e in root]
    ET.SubElement(root,'link',name='r3d_tcp')
    j=ET.SubElement(root,'joint',name='r3d_tcp_mount',type='fixed')
    ET.SubElement(j,'parent',link=model.ee_frame);ET.SubElement(j,'child',link='r3d_tcp')
    ET.SubElement(j,'origin',xyz=' '.join(map(str,tool[:3,3])),rpy=' '.join(map(str,Rotation.from_matrix(tool[:3,:3]).as_euler('xyz'))))
    assert [ET.tostring(e) for e in list(root)[:-2]]==before
    xml=ET.tostring(root,encoding='unicode')
    srdf=ET.Element('robot',name=root.attrib['name']);g=ET.SubElement(srdf,'group',name='r3d_arm')
    ET.SubElement(g,'chain',base_link=model.base_frame,tip_link='r3d_tcp')
    return xml,ET.tostring(srdf,encoding='unicode')


class ExternalIKError(RuntimeError):pass


class ExternalIKClient:
    """One owned child and explicit model identity; no ROS control interfaces."""
    def __init__(self,model,T_ee_tcp,*,solver,mode,backend,runtime_prefix,output_dir,
                 timeout_s=.02,max_iterations=500,pink_python=None,pink_worker=None):
        if solver not in ('moveit_kdl','trac_ik','pink'):raise ValueError('unknown upstream solver')
        if mode not in ('full_pose','position_only'):raise ValueError('native task constraints NOT_SUPPORTED; no implicit target editing')
        if not np.isfinite(timeout_s) or not 0<timeout_s<=2 or not 1<=max_iterations<=2000:raise ValueError('invalid upstream budget')
        self.model=model;self.ik=ReferencePoseIK(model,T_ee_tcp=T_ee_tcp)
        self.solver=solver;self.mode=mode;self.closed=False
        out=Path(output_dir);out.mkdir(parents=True,exist_ok=True)
        xml,srdf=tcp_description(model,T_ee_tcp)
        prefix=Path(runtime_prefix).resolve();backend=Path(backend).resolve()
        env=dict(os.environ,ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID='96',ROS_LOG_DIR=str((out/'ros_logs').resolve()),
            OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
        # Retain model resource prefixes; eliminate the unrelated desktop TRAC overlay.
        resource_prefixes=[p for p in env.get('AMENT_PREFIX_PATH','').split(':') if p and (Path(p)/'share/ament_index/resource_index/packages/jetrover_description').exists()]
        env['AMENT_PREFIX_PATH']=':'.join(resource_prefixes+[str(prefix),'/opt/ros/humble'])
        env['LD_LIBRARY_PATH']=':'.join([str(prefix/'lib'),'/opt/ros/humble/lib','/opt/ros/humble/lib/x86_64-linux-gnu','/usr/local/lib'])
        command=[str(backend)]
        if solver=='pink':
            if pink_python is None or pink_worker is None:raise ValueError('isolated Pink Python and worker required')
            python=Path(pink_python).absolute();worker=Path(pink_worker).resolve()
            if not python.is_file() or not worker.is_file():raise ValueError('missing Pink runtime')
            command=[str(python),str(worker)];env['PYTHONPATH']='';env['PYTHONNOUSERSITE']='1'
            env['LD_LIBRARY_PATH']=str(python.parent.parent/'lib/python3.10/site-packages/cmeel.prefix/lib')
        elif not backend.is_file():raise ValueError('missing upstream bridge')
        self.log=(out/'stderr.log').open('w')
        self.process=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.log,
            text=True,bufsize=1,env=env,start_new_session=True)
        self.selector=selectors.DefaultSelector();self.selector.register(self.process.stdout,selectors.EVENT_READ)
        self.deadline_s=max(5.,timeout_s+3.)
        try:
            self.ready=self._call(dict(op='initialize',urdf_xml=xml,urdf_sha256=sha256(xml.encode()).hexdigest(),
                srdf_xml=srdf,base_frame=model.base_frame,tip_frame='r3d_tcp',joint_order=list(model.joint_order),
                solver=solver,mode=mode,timeout_s=timeout_s,max_iterations=max_iterations))
            if self.ready['joint_order']!=list(model.joint_order):raise ExternalIKError('native joint order mismatch')
            np.testing.assert_allclose(self.ready['limits'],model.limits,atol=1e-12,rtol=0)
            if self.ready['urdf_sha256']!=sha256(xml.encode()).hexdigest():raise ExternalIKError('native model identity mismatch')
            libraries=[]
            if solver!='pink':
                for line in Path(f'/proc/{self.process.pid}/maps').read_text().splitlines():
                    p=line.split()[-1]
                    if p.startswith('/') and ('libtrac_ik.so' in p or 'libmoveit_kdl_kinematics_plugin.so' in p):
                        if p not in libraries:libraries.append(p)
                if solver=='trac_ik' and str(prefix/'lib/libtrac_ik.so') not in libraries:raise ExternalIKError('unexpected TRAC runtime library')
            self.identity=dict(solver=solver,mode=mode,ready=self.ready,command_executable_sha256=sha256(Path(command[0]).read_bytes()).hexdigest(),
                bridge_source_model_sha256=model.metadata()['expanded_urdf_sha256'],tcp_model_sha256=sha256(xml.encode()).hexdigest(),
                srdf_sha256=sha256(srdf.encode()).hexdigest(),loaded_libraries={p:sha256(Path(p).read_bytes()).hexdigest() for p in libraries},
                timeout_s=timeout_s,max_iterations=max_iterations,native_task_constraints='NOT_IMPLEMENTED_IN_THIS_ADAPTER',
                offline_only=True,collision='COLLISION_VALIDATION_DEFERRED')
        except BaseException:
            self.close(graceful=False);raise

    def _call(self,request):
        if self.closed:raise ExternalIKError('client closed')
        try:
            self.process.stdin.write(json.dumps(request,allow_nan=False)+'\n');self.process.stdin.flush()
            if not self.selector.select(self.deadline_s):raise ExternalIKError('upstream response timeout')
            line=self.process.stdout.readline()
            if not line:raise ExternalIKError('upstream process exited; inspect stderr.log')
            reply=json.loads(line)
            if not reply.get('ok'):raise ExternalIKError(reply.get('error','invalid native response'))
            return reply
        except (OSError,ValueError) as e:raise ExternalIKError(str(e)) from e

    def solve(self,target,q_previous):
        target=validate_transform(target);seed=self.model.validate_q(q_previous)
        started=time.perf_counter();result=self._call(dict(op='solve',target=target.tolist(),seed=seed.tolist()))
        result['round_trip_wall_s']=time.perf_counter()-started
        q=self.model.validate_q(result['q']);actual=self.ik.tcp(q)
        delta=float(np.max(abs(actual-validate_transform(result['native_fk']))))
        if delta>1e-8:raise ExternalIKError('native/PyKDL FK mismatch')
        result.update(fk_verified_T_base_tcp=actual.tolist(),position_error_m=float(np.linalg.norm(actual[:3,3]-target[:3,3])),
            orientation_error_rad=float(Rotation.from_matrix(target[:3,:3]@actual[:3,:3].T).magnitude()),
            joint_margin_min_rad=float(np.minimum(q-self.model.limits[:,0],self.model.limits[:,1]-q).min()),
            native_pykdl_fk_max_difference=delta,source_frame='base_link',target_frame='r3d_tcp')
        return result

    def close(self,*,graceful=True):
        if self.closed:return
        try:
            if graceful and self.process.poll() is None:self._call(dict(op='close'))
            if self.process.poll() is None:
                try:self.process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    os.killpg(self.process.pid,signal.SIGTERM)
                    try:self.process.wait(timeout=2)
                    except subprocess.TimeoutExpired:os.killpg(self.process.pid,signal.SIGKILL);self.process.wait(timeout=2)
        finally:
            self.closed=True;self.selector.close()
            for stream in (self.process.stdin,self.process.stdout):stream.close()
            self.log.close()

    def __enter__(self):return self
    def __exit__(self,*args):self.close()
