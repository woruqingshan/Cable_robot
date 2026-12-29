"""D405 + actual diagnostic feedback to optional PolicyClient; no actuator imports."""
import argparse,base64,json,time,uuid
from pathlib import Path
from hashlib import sha256
import rclpy
from sensor_msgs.msg import Image,CameraInfo
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
from cable_robot_vla.real_camera import CameraRecordAdapter,stamp_ns
from cable_robot_vla.real_recording import RealRecorder
from cable_robot_vla.robot_state_provider import RobotStateProvider
from cable_robot_vla.policy_client import PolicyClient
from vla_protocol.research import ResearchObservation
from vla_protocol import codec
from vla_protocol.png import encode_rgb
from vla_protocol.profiles import RuntimeLimits
from vla_protocol.camera_pairing import FrameBuffer, TimedFrame, pair_environment
from cable_robot_vla.research_camera import research_images
from cable_robot_vla.dual_camera_preview import start_preview
from cable_robot_vla.observation_schedule import ObservationSchedule, current_feedback

def validate_candidate(candidate, *, policy_type=None, native_space=None, shape=None):
 if policy_type and candidate.policy.policy_type!=policy_type:raise ValueError('UNEXPECTED_POLICY_TYPE')
 if native_space and candidate.native_action_space!=native_space:raise ValueError('UNEXPECTED_NATIVE_SPACE')
 if shape and candidate.shape!=shape:raise ValueError('UNEXPECTED_NATIVE_SHAPE')
 if candidate.synthetic or candidate.semantics!='unknown':raise ValueError('EXPECTED_NON_SYNTHETIC_UNKNOWN_NATIVE_ACTION')
 if shape and (len(candidate.values)!=shape[0] or any(len(row)!=shape[1] for row in candidate.values)):
  raise ValueError('INCOMPLETE_NATIVE_ACTION')
 if shape and candidate.horizon and (candidate.horizon.generated!=shape[0] or candidate.horizon.transmitted!=shape[0]):
  raise ValueError('INCOMPLETE_NATIVE_HORIZON')

def main(on_record=None,gate=None):
 p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--seconds',type=float,default=30);p.add_argument('--server-url');p.add_argument('--instruction',default='Inspect the RJ45 cable and network port.')
 p.add_argument('--model-id',default='smolvla_base_research_inspection_v1');p.add_argument('--request-timeout-s',type=float,default=30.)
 p.add_argument('--expected-policy-type');p.add_argument('--expected-native-space');p.add_argument('--expected-shape',type=int,nargs=2,metavar=('H','D'))
 p.add_argument('--camera-id',choices=('real_rgb','wrist_rgb'),default='real_rgb')
 p.add_argument('--wrist-camera-topic',default='/d405/wrist/color/image_rect_raw')
 p.add_argument('--environment-camera-topic',default='')
 p.add_argument('--environment-depth-topic',default='/environment/depth/image_raw')
 p.add_argument('--environment-info-topic',default='/environment/rgb/camera_info')
 p.add_argument('--environment-depth-info-topic',default='/environment/depth/camera_info')
 p.add_argument('--camera-pairing-basis',choices=('source_verified','host_receive_diagnostic'),default='source_verified')
 p.add_argument('--camera-time-semantics-verified',action='store_true')
 p.add_argument('--max-camera-skew-s',type=float,default=.05)
 p.add_argument('--camera-identities',type=Path)
 p.add_argument('--preview-port',type=int)
 p.add_argument('--feedback-pairing-policy',choices=('latest','bounded_wait'),default='latest')
 p.add_argument('--record-preview-sensors',action='store_true',help='opt in to sensor file saving during indefinite preview')
 p.add_argument('--sensor-record-hz',type=float,default=2.)
 p.add_argument('--shadow-r2',action='store_true',help='save offline-only JetRover URDF IK candidates; never publish motion')
 p.add_argument('--model-config',default='workspace_analysis/config/workspace.yaml')
 p.add_argument('--max-receive-pair-skew-s',type=float,default=None,
                help='optional host receive-time guard; shadow R2 defaults to 0.02 s')
 a=p.parse_args()
 if not (0<a.seconds<=600 or a.seconds==0 and (a.preview_port or (gate and on_record)) and not a.server_url) or not 0<a.request_timeout_s<=300 or a.expected_shape is not None and any(n<=0 for n in a.expected_shape):p.error('invalid duration, timeout or expected shape')
 if a.shadow_r2 and (not a.server_url or a.expected_policy_type!='pi05_libero' or a.expected_native_space!='pi05_libero_osc_pose_native_v1' or a.expected_shape!=[10,7]):
  p.error('--shadow-r2 requires a pi05_libero /v1/inspect server and explicit [10,7] identity checks')
 if a.shadow_r2 and a.max_receive_pair_skew_s is None:a.max_receive_pair_skew_s=.02
 if a.max_receive_pair_skew_s is not None and not 0<a.max_receive_pair_skew_s<=.02:
  p.error('host receive-time skew guard must be in (0,0.02] seconds')
 if a.environment_camera_topic and (a.camera_id!='wrist_rgb' or a.environment_camera_topic==a.wrist_camera_topic):
  p.error('distinct environment topic and --camera-id wrist_rgb required')
 if not 0<a.max_camera_skew_s<=.05:p.error('camera window must be in (0,0.05]')
 if a.preview_port is not None and not 1024<=a.preview_port<=65535:p.error('invalid loopback preview port')
 if a.camera_pairing_basis=='host_receive_diagnostic' and a.camera_time_semantics_verified:
  p.error('host receive diagnostics must not claim verified source clocks')
 if a.environment_camera_topic and a.max_receive_pair_skew_s is None:a.max_receive_pair_skew_s=.02
 identities=json.loads(a.camera_identities.read_text()) if a.camera_identities else {}
 shadow_model=shadow_fk=shadow_ik=None
 if a.shadow_r2:
  import numpy as np
  from workspace_analysis.robot.model import load_model
  from workspace_analysis.robot.fk import ForwardKinematics
  from workspace_analysis.retargeting.reference_ik import ReferencePoseIK
  from workspace_analysis.retargeting.pipeline import retarget_offline
  shadow_model=load_model(a.model_config);shadow_fk=ForwardKinematics(shadow_model)
  shadow_ik=ReferencePoseIK(shadow_model,fk=shadow_fk,T_ee_tcp=np.eye(4))
 r=RealRecorder(a.output,{'mode':'research_inspection_only','execution':False});manifest=json.loads((r.path/'manifest.json').read_text());manifest['profile']='real_research_inspection_v1';(r.path/'manifest.json').write_text(json.dumps(manifest,indent=2))
 cam=CameraRecordAdapter(r,sample_hz=a.sensor_record_hz,camera_id='wrist_rgb' if a.environment_camera_topic else None,device_identity=identities.get('wrist_rgb'),record_samples=a.seconds!=0 or a.record_preview_sensors or gate is not None);state=RobotStateProvider();state.configure_raw_conversion('/home/ubuntu/ros2_ws/src/driver/servo_controller/config/servo_controller.yaml')
 environment_cam=CameraRecordAdapter(r,sample_hz=a.sensor_record_hz,camera_id='environment_rgb',device_identity=identities.get('environment_rgb'),record_samples=a.seconds!=0 or a.record_preview_sensors or gate is not None) if a.environment_camera_topic else None
 wrist_buffer=FrameBuffer(30);environment_buffer=FrameBuffer(8);pairing_samples=[]
 latest={};raw_feedback_times=[];session=uuid.uuid4().hex;seq=0;errors=[];results=[];observations=[];feedback_times=[];shadow_results=[]
 client=PolicyClient(a.server_url,research_inspection=True,limits=RuntimeLimits(request_timeout_s=a.request_timeout_s,max_horizon=64)) if a.server_url else None
 rclpy.init();node=rclpy.create_node('stage1_research_inspection')
 def status(m):
  d=json.loads(m.data);latest.setdefault('first_feedback',d);latest['feedback']=d;latest['feedback_received']=time.monotonic();feedback_times.append(time.monotonic())
 def raw_feedback(m):
  raw_feedback_times.append(time.monotonic())
  latest['raw_report']=json.loads(m.data);latest['raw_received']=time.monotonic()
  latest['raw_complete_count']=latest.get('raw_complete_count',0)+int(latest['raw_report'].get('complete') is True)
 def rgb(m):
  now=time.monotonic()
  if not wrist_buffer.offer(TimedFrame(m,stamp_ns(m),'driver_ros_header_unverified_acquisition',now)):return
  saved=cam.rgb(m)
  if saved:latest['rgb']=(m,dict(cam.provenance),now)
 def environment_rgb(m):
  now=time.monotonic()
  if environment_buffer.offer(TimedFrame(m,stamp_ns(m),'driver_ros_header_unverified_acquisition',now)):
   environment_cam.rgb(m)
 def depth(m):cam.depth(m)
 def protect(fn):
  def wrapped(m):
   try:fn(m)
   except Exception as e:errors.append({'at':time.time(),'sensor_error':str(e)})
  return wrapped
 node.create_subscription(String,'/idc_vla/real/feedback/status',protect(status),10)
 node.create_subscription(String,'/idc_vla/real/raw_feedback',protect(raw_feedback),10)
 node.create_subscription(Image,a.wrist_camera_topic,protect(rgb),qos_profile_sensor_data)
 node.create_subscription(Image,'/d405/wrist/depth/image_rect_raw',protect(depth),qos_profile_sensor_data)
 for kind in ['color','depth']:
  node.create_subscription(CameraInfo,f'/d405/wrist/{kind}/camera_info',protect(lambda m,k=kind:cam.camera_info(k,m)),qos_profile_sensor_data)
 if environment_cam:
  node.create_subscription(Image,a.environment_camera_topic,protect(environment_rgb),qos_profile_sensor_data)
  if a.environment_depth_topic:node.create_subscription(Image,a.environment_depth_topic,protect(environment_cam.depth),qos_profile_sensor_data)
  for kind,topic in [('rgb',a.environment_info_topic),('depth',a.environment_depth_info_topic)]:
   if topic:node.create_subscription(CameraInfo,topic,protect(lambda m,k=kind:environment_cam.camera_info(k,m)),qos_profile_sensor_data)
 preview=None
 def preview_snapshot():
  snapshots={role:list(buf.frames) for role,buf in [('wrist',wrist_buffer),('environment',environment_buffer)]}
  now=time.monotonic();images={}
  for role,frames in snapshots.items():
   fresh=[f for f in frames if 0<=now-f.received_at<=.5]
   if fresh:images[role]=cam.bridge.imgmsg_to_cv2(fresh[-1].value,desired_encoding='bgr8')
  display_pairing=latest.get('pairing')
  if environment_cam and snapshots['wrist']:
   _,display_pairing=pair_environment(snapshots['wrist'][-1],snapshots['environment'],now=now,
       basis=a.camera_pairing_basis,source_verified=a.camera_time_semantics_verified,max_skew_s=a.max_camera_skew_s)
  status=dict(wrist=cam.status(),environment=environment_cam.status() if environment_cam else None,
              pairing=display_pairing,feedback=latest.get('feedback'),feedback_receive_age_s=None if 'feedback_received' not in latest else max(0.,time.monotonic()-latest['feedback_received']),
              wrist_age_s=None if not snapshots['wrist'] else now-snapshots['wrist'][-1].received_at,
              environment_age_s=None if not snapshots['environment'] else now-snapshots['environment'][-1].received_at)
  return status,images
 if a.preview_port:preview=start_preview(preview_snapshot,a.preview_port)
 import subprocess
 # Runtime exports have no .git. Preserve file hashes and mark repository metadata unknown.
 checkout=Path('.git').exists()
 source_identity={'git_revision':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip() if checkout else None,
                  'working_tree_dirty':bool(subprocess.check_output(['git','status','--porcelain'],text=True).strip()) if checkout else None,
                  'source_sha256':{}}
 for name in ['deployment/local/stage1_inspection.py','cable_robot_vla/cable_robot_vla/real_camera.py',
              'cable_robot_vla/cable_robot_vla/research_camera.py','cable_robot_vla/cable_robot_vla/dual_camera_preview.py',
              'vla_protocol/src/vla_protocol/camera_pairing.py','vla_protocol/src/vla_protocol/research.py','cable_robot_vla/cable_robot_vla/observation_schedule.py']:
  source_identity['source_sha256'][name]=sha256(Path(name).read_bytes()).hexdigest()
 manifest['source_identity']=source_identity;manifest['camera_identities']=identities
 (r.path/'manifest.json').write_text(json.dumps(manifest,indent=2))
 start=time.monotonic()
 schedule=ObservationSchedule(start,wait_s=.12 if a.feedback_pairing_policy=='bounded_wait' and a.max_receive_pair_skew_s is not None else 0.)
 performance=[]
 try:
  while a.seconds==0 or time.monotonic()-start<a.seconds or (client and client.busy) or schedule.pending is not None:
   rclpy.spin_once(node,timeout_sec=.005);now=time.monotonic()
   if client and client.busy:
    try:
     result=client.poll()
     if result:
      validate_candidate(result.candidate,policy_type=a.expected_policy_type,native_space=a.expected_native_space,shape=a.expected_shape)
      data=result.candidate.model_dump();data.update(round_trip_s=result.round_trip_s,encoding_s=result.encoding_s);results.append(data)
      with (r.path/'inference_responses.jsonl').open('a') as f:f.write(json.dumps(data)+'\n')
      if a.shadow_r2:
       q0=shadow_model.validate_q(result.observation.joints.positions)
       source_T0=shadow_fk(q0)
       rows={mode:retarget_offline(result.candidate.model_dump(),shadow_ik,q0,source_T0,np.eye(4),mode=mode)
             for mode in ('source_faithful','tool_local')}
       evidence={'request_id':result.observation.request_id,'observation_seq':result.observation.observation_seq,
                 'feedback_sequence':result.observation.feedback_report['sequence'],
                 'source_type':result.observation.feedback_report['source_type'],
                 'q0_nominal_rad':q0.tolist(),'model_metadata':shadow_model.metadata(),
                 'source_pose_assumption':'source_T0_equals_uncalibrated_JetRover_EE_pose',
                 'frame_map_assumption':'identity_unmeasured','tcp_assumption':'EE_equals_TCP_unmeasured',
                 'offline_only':True,'research_only':True,'hardware_validated':False,'physical_motion_not_run':True,
                 'results':rows}
       (r.path/f'shadow_{result.observation.observation_seq:06d}.json').write_text(json.dumps(evidence,indent=2)+'\n')
       shadow_results.append({'request_id':evidence['request_id'],'observation_seq':evidence['observation_seq'],
                              'modes':{mode:{'completed_steps':row['completed_steps'],'first_failure_index':row['first_failure_index']}
                                       for mode,row in rows.items()}})
    except Exception as e:errors.append({'at':time.time(),'inference_error':str(e)})
   if gate:
    decision=gate()
    if decision=="stop":break
    if decision=="wait":continue
   if not (client and client.busy) and schedule.current(now,allow_new=(a.seconds==0 and gate is not None) or now-start<a.seconds):
    slot=schedule.pending
    if slot.checks and now>slot.deadline:
     reason=slot.last_reason
     schedule.reject(reason,now)
     errors.append({'at':time.time(),'observation_error':reason})
     continue
    try:
     report,report_received=current_feedback(latest,now,latest.get('last_observation_feedback_sequence',-1))
     if a.max_receive_pair_skew_s is None:
      m,im,received=latest['rgb'];raw=(r.path/im['png_path']).read_bytes()
     else:
      if not wrist_buffer.frames:raise ValueError('NO_RGB_FRAME')
      selected=wrist_buffer.nearest_receive(report_received,now=now)
      if selected is None:raise ValueError('NO_FRESH_RGB_FRAME')
      m,received=selected.value,selected.received_at
      if a.feedback_pairing_policy=='bounded_wait' and stamp_ns(m)<=latest.get('last_observation_wrist_source_ns',-1):
       raise ValueError('RGB_FRAME_REUSED')
      if abs(received-report_received)>a.max_receive_pair_skew_s:raise ValueError('IMAGE_STATE_RECEIVE_SKEW_EXCEEDED')
      if not environment_cam:
       if m.encoding not in ('rgb8','bgr8') or m.is_bigendian!=0:raise ValueError('UNSUPPORTED_RGB_ENCODING')
       bgr=cam.bridge.imgmsg_to_cv2(m,desired_encoding='bgr8')
       if bgr.dtype.name!='uint8' or tuple(bgr.shape)!=(m.height,m.width,3):raise ValueError('RGB_CONVERSION_MISMATCH')
       raw=encode_rgb(m.width,m.height,bgr[:,:,::-1].copy().tobytes())
       (r.path/f'images/inspection_{seq:06d}.png').write_bytes(raw)
     channels=report['channels']
     feedback_age=now-latest['feedback_received'];image_age=now-received
     if not 0<=feedback_age<=.5:raise ValueError('STALE_FEEDBACK_RECEIVE_AGE')
     raw_age=now-report_received
     if not 0<=raw_age<=.5:raise ValueError('STALE_RAW_FEEDBACK_RECEIVE_AGE')
     if not 0<=image_age<=.5:raise ValueError('STALE_RGB_RECEIVE_AGE')
     joint_stamp={'nanoseconds':max(x['response_received_at_ns'] for x in channels[:5]),'clock_domain':'host_monotonic_group_end_not_sample'}
     grip_stamp={'nanoseconds':channels[5]['response_received_at_ns'],'clock_domain':'host_monotonic_receive_not_sample'}
     conv=state.offer_diagnostic_report(report)
     if 'positions' not in conv:raise ValueError('INVALID_NOMINAL_CONVERSION')
     ready_at=time.monotonic()
     if schedule.wait_s and ready_at>slot.deadline:raise ValueError('PAIRING_WAIT_EXPIRED')
     if environment_cam:
      wrist_frame=TimedFrame(m,stamp_ns(m),'driver_ros_header_unverified_acquisition',received)
      images,pairing=research_images(wrist_frame,environment_buffer.frames,now=now,
         basis=a.camera_pairing_basis,source_verified=a.camera_time_semantics_verified,
         max_skew_s=a.max_camera_skew_s,identities=identities)
      latest['pairing']=pairing;pairing_samples.append(pairing)
     else:
      images=[dict(camera_id=a.camera_id,frame_id=m.header.frame_id,stamp=dict(nanoseconds=stamp_ns(m),clock_domain='driver_ros_header_unverified_acquisition'),width=m.width,height=m.height,codec='png',pixel_encoding='rgb8',sha256=sha256(raw).hexdigest(),data_base64=base64.b64encode(raw).decode())]
     values=dict(schema_version=1,request_id=uuid.uuid4().hex,session_id=session,observation_seq=seq,task_revision=0,robot_id='jetrover_real_inspection',robot_profile_id='jetrover_joint_abs_rad_v1',state_revision=report['sequence'],scene_id='unregistered_static_scene',scene_sha256='0'*64,model_id=a.model_id,instruction=a.instruction,joints=dict(names=conv['joint_names'][:5],positions=conv['positions'][:5],unit='rad',stamp=joint_stamp),gripper=dict(name='r_joint',position=conv['positions'][5],unit='rad',stamp=grip_stamp,simulated=False,calibrated=False),images=images,feedback_report=report,conversion_evidence=conv,timing_evidence=dict(feedback_receive_age_s=raw_age,image_receive_age_s=image_age,receive_pair_difference_s=abs(report_received-received),physical_synchronization_verified=False))
     if environment_cam:values['timing_evidence'].update(pairing)
     o=ResearchObservation.model_validate(values);encode_at=time.monotonic();body=codec.dumps(o);encoded=time.monotonic();(r.path/f'observation_{seq:06d}.json').write_bytes(body);observations.append({'request_id':o.request_id,'bytes':len(body),'seq':seq,'timing':values['timing_evidence']});latest['last_observation_feedback_sequence']=report['sequence'];seq+=1
     finished_at=time.monotonic()
     performance.append({'build_s':finished_at-ready_at,'feedback_age_at_finish_s':finished_at-report_received,
                         'image_age_at_finish_s':finished_at-received})
     schedule.accept(ready_at,finished_at,feedback_sequence=report['sequence'],wrist_source_ns=stamp_ns(m))
     latest['last_observation_wrist_source_ns']=stamp_ns(m)
     if client:client.submit(o)
     if on_record:on_record(body,ready_at,encoded-encode_at)
    except Exception as e:
     reason=str(e)
     retryable=reason in ('WAITING_FOR_FEEDBACK','FEEDBACK_INVALID_NO_QUERY_OR_INFERENCE',
        'RAW_FEEDBACK_INVALID','WAITING_FOR_RAW_FEEDBACK','FEEDBACK_CURRENT_FAULT','RAW_SEQUENCE_REUSED','RGB_FRAME_REUSED','NO_RGB_FRAME',
        'NO_FRESH_RGB_FRAME','IMAGE_STATE_RECEIVE_SKEW_EXCEEDED',
        'STALE_FEEDBACK_RECEIVE_AGE','STALE_RAW_FEEDBACK_RECEIVE_AGE','STALE_RGB_RECEIVE_AGE')
     if schedule.pending is None:
      errors.append({'at':time.time(),'submission_error':reason})
     elif schedule.reject(reason,time.monotonic(),retryable=retryable):
      errors.append({'at':time.time(),'observation_error':reason})
 except KeyboardInterrupt:
  pass
 finally:
  if preview:preview.shutdown();preview.server_close()
  if client:client.close()
  node.destroy_node()
  if rclpy.ok():rclpy.shutdown()
  metrics=dict(duration_s=time.monotonic()-start,model_id=a.model_id,server_url=a.server_url,request_timeout_s=a.request_timeout_s,expected_policy_type=a.expected_policy_type,expected_native_space=a.expected_native_space,expected_shape=a.expected_shape,camera_id=a.camera_id,max_receive_pair_skew_s=a.max_receive_pair_skew_s,shadow_r2=a.shadow_r2,shadow_results=shadow_results,observations=observations,responses=len(results),camera=cam.status(),environment_camera=environment_cam.status() if environment_cam else None,pairing_samples=pairing_samples,frame_rejections=dict(wrist=dict(wrist_buffer.rejections),environment=dict(environment_buffer.rejections)),source_identity=source_identity,scheduling={'policy':a.feedback_pairing_policy,**schedule.status()},performance=performance,raw_feedback_received=len(raw_feedback_times),raw_feedback_complete=latest.get('raw_complete_count',0),initial_feedback=latest.get('first_feedback'),feedback_status_hz=(len(feedback_times)-1)/(feedback_times[-1]-feedback_times[0]) if len(feedback_times)>1 else None,errors=errors,final_feedback=latest.get('feedback'))
  (r.path/'metrics.json').write_text(json.dumps(metrics,indent=2));r.observations.close();r.events.close();print(str(r.path),json.dumps({'observations':len(observations),'responses':len(results),'errors':len(errors)}))
if __name__=='__main__':main()
