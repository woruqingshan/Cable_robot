"""Frozen feedback driver + local Motion API under ROS, with a fake serial FD."""
import os
from pathlib import Path
import subprocess
import sys

import pytest

from patches.jetrover_readback.prepare_feedback_stage import stage


def test_motion_and_feedback_share_one_mock_transport(tmp_path):
    pytest.importorskip('rclpy')
    vendor = Path('/home/ubuntu/ros2_ws/src/driver/ros_robot_controller/ros_robot_controller')
    if not vendor.exists():
        pytest.skip('audited vendor source unavailable')
    output = tmp_path / 'package'
    policy = Path(__file__).parents[2] / 'cable_robot_control/config/general_motion.example.json'
    socket_path = output / 'private' / 'driver.sock'
    stage(output, vendor, 'a' * 40, tmp_path / 'recordings',
          general_motion_policy=policy, motion_socket=socket_path)
    socket_path.parent.mkdir(mode=0o700)
    script = tmp_path / 'exercise.py'
    script.write_text(r'''
import json,queue,struct,sys,time
from pathlib import Path
root=Path(sys.argv[1]);sys.path.insert(0,str(root))
from patches.jetrover_readback import guarded_readback as guard
guard.claim_linux_exclusive=lambda port:None
sys.modules['ros_robot_controller.guarded_readback']=guard
import serial
ports=[]
class Port:
 def __init__(self,*args,**kwargs):
  assert not ports
  ports.append(self);self.write_timeout=kwargs['write_timeout'];self.q=queue.Queue()
  self.pulses={1:500,2:760,3:20,4:220,5:500,10:500};self.moves=0;self.stops=0;self.requests=0
  self.is_open=False;self.drop_id=None
 def setPort(self,p):self.port=p
 def open(self):self.is_open=True
 def close(self):self.is_open=False
 def fileno(self):return 123
 def cancel_read(self):self.q.put(b'')
 def read(self,*args):
  try:return self.q.get(timeout=.02)
  except queue.Empty:return b''
 def write(self,b):
  from ros_robot_controller.ros_robot_controller_sdk import checksum_crc8
  b=bytes(b);assert b[2]==5,b.hex()
  if b[4]==1:
   self.moves+=1
   count=b[7]
   for n in range(count):
    i,p=struct.unpack_from('<BH',b,8+3*n);self.pulses[i]=p
   return len(b)
  if b[4]==3:
   self.stops+=1;return len(b)
  assert b[4]==5 and len(b)==7,b.hex()
  i=b[5];self.requests+=1
  if i==self.drop_id:return len(b)
  data=bytes([0xaa,0x55,5,5])+struct.pack('<BBbh',i,5,0,self.pulses[i])
  data+=bytes([checksum_crc8(data[2:])])
  for v in data:self.q.put(bytes([v]))
  return len(b)
serial.Serial=Port
sys.argv=[__file__,'--ros-args','--params-file',str(root/'feedback.json')]
from cable_robot_control.unified_feedback_node import UnifiedFeedbackNode
from cable_robot_control.general_motion import CONFIRMATION
from cable_robot_control.motion_socket import request
import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String
node=UnifiedFeedbackNode();executor=SingleThreadedExecutor();executor.add_node(node)
monitor=rclpy.create_node('manual_motion_mock_monitor');executor.add_node(monitor)
states=[]
subscription=monitor.create_subscription(String,'/idc_vla/real/feedback/pulse_state',
 lambda msg:states.append(json.loads(msg.data)),10)
def spin(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:executor.spin_once(timeout_sec=.01)
path=root/'private/driver.sock'
try:
 spin(.5)
 assert node.collector.snapshot()['valid']
 assert states and any(row['valid'] and len(row['raw_pulses'])==6 for row in states)
 assert request(path,'status')['authorized'] is False
 token=request(path,'authorize',reference='mock local operator',confirmation=CONFIRMATION,ttl_s=10)['token']
 accepted=request(path,'move',token=token,targets={'1':505},duration_s=.4)
 assert accepted['state']=='ACCEPTED' and ports[0].moves==0
 spin(1.7)
 status=request(path,'status',command_id=accepted['command_id'])
 assert status['command']['state']=='REPORTED',status
 assert status['actual_pulses']['1']==505 and ports[0].moves==1
 assert ports[0].requests>20 and ports[0].stops==0
 # A later missing ID3 reply must pause readback and revoke motion permission.
 ports[0].drop_id=3
 spin(.5)
 failed=request(path,'status')
 assert node.collector.paused and failed['fault']=='READ_TIMEOUT',failed
 assert failed['authorized'] is False
 request_count=ports[0].requests
 spin(.2)
 assert ports[0].requests==request_count  # No automatic retry of ambiguous ID3 read.
 from cable_robot_control.general_motion import MotionRejected
 try:request(path,'move',token=token,targets={'1':510},duration_s=.4)
 except MotionRejected:pass
 else:raise AssertionError('motion after feedback timeout must be refused')
 assert len(ports)==1
finally:
 executor.shutdown(timeout_sec=1);node.close_feedback();monitor.destroy_node();node.destroy_node();rclpy.shutdown()
assert not ports[0].is_open
print('MOCK_GENERAL_MOTION_ROS_PASS')
''')
    env = dict(os.environ, ROS_DOMAIN_ID='117', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
               PYTHONDONTWRITEBYTECODE='1')
    result = subprocess.run([sys.executable, str(script), str(output)], env=env,
                            text=True, capture_output=True, timeout=30)
    assert result.returncode == 0, result.stdout + result.stderr
    assert 'MOCK_GENERAL_MOTION_ROS_PASS' in result.stdout
