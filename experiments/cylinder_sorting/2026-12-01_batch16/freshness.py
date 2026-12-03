"""Feedback freshness policy and independent ROS feedback executor."""
import json
import math
from pathlib import Path
import threading
import time

MAX_AGE=1.
STILL_SPEED=.001
WAIT=10.

def run_queue():
    try:
        fields=Path('/proc/loadavg').read_text().split()
        running,total=fields[3].split('/')
        return {'runnable':int(running),'total_tasks':int(total),'load_1m':float(fields[0])}
    except (OSError,ValueError,IndexError):
        return None

def finite_slow(values):
    return bool(values) and len(values)==5 and all(math.isfinite(v) and abs(v)<=STILL_SPEED for v in values)

def ensure_arm(snapshot, moving, phase, record, clock=time.monotonic, sleep=time.sleep):
    """Require fresh arm feedback; wait only with independent proof of stillness."""
    started=clock(); waited=False
    while True:
        now=clock();data=snapshot();stamp=data.get('arm_stamp')
        age=None if stamp is None else max(0.,now-stamp)
        if age is not None and age<=MAX_AGE:
            return {'wait_s':now-started,'waited':waited,'age_s':age}
        waited=True
        record({'event':'stale_arm_sample','age_s':age,'phase':phase,'moving':moving,
                'elapsed_wait_s':now-started,'cpu_run_queue':run_queue()})
        if moving:
            raise RuntimeError('Arm feedback exceeded 1 s while a trajectory was executing.')
        js=data.get('joint_stamp')
        if (js is None or now-js>MAX_AGE or not finite_slow(data.get('joint_velocity'))
                or not finite_slow(data.get('command_velocity'))
                or not finite_slow(data.get('measured_velocity'))):
            raise RuntimeError('Cannot establish stationary commanded and measured arm velocity while feedback is stale.')
        if now-started>=WAIT:
            raise RuntimeError('Stationary arm feedback remained stale for 10 s.')
        sleep(min(.1,max(0.,WAIT-(now-started))))

class FeedbackMonitor:
    """Dedicated executor for arm, gripper, and joint-state subscriptions."""
    def __init__(self,on_arm,phase,log_path):
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from control_msgs.msg import JointTrajectoryControllerState
        self.lock=threading.Lock();self.data={};self.on_arm=on_arm;self.phase=phase
        self.path=Path(log_path);self.log_lock=threading.Lock()
        self.node=Node('batch13_feedback_monitor')
        self.node.create_subscription(JointTrajectoryControllerState,'/arm_controller/controller_state',self.arm,qos_profile_sensor_data)
        self.node.create_subscription(JointTrajectoryControllerState,'/gripper_controller/controller_state',self.grip,qos_profile_sensor_data)
        self.node.create_subscription(JointState,'/joint_states',self.joints,qos_profile_sensor_data)
        self.executor=SingleThreadedExecutor();self.executor.add_node(self.node)
        self.thread=threading.Thread(target=self.executor.spin,name='batch13-feedback',daemon=True)
        self.thread.start()

    def record(self,event):
        event['wall_monotonic_s']=time.monotonic()
        with self.log_lock, self.path.open('a') as f:f.write(json.dumps(event,allow_nan=False)+'\n')

    def arm(self,msg):
        now=time.monotonic()
        names=[f'joint_{i}' for i in range(1,6)]
        if (set(msg.joint_names)!=set(names) or len(msg.feedback.positions)!=5 or
                not all(math.isfinite(v) for v in msg.feedback.positions)):
            self.record({'event':'invalid_arm_feedback','phase':self.phase(),'cpu_run_queue':run_queue()})
            return
        with self.lock:
            old=self.data.get('arm_stamp')
            self.data.update(arm_stamp=now,command_velocity=list(msg.reference.velocities),
                             measured_velocity=list(msg.feedback.velocities),
                             arm_names=list(msg.joint_names),
                             command_position=list(msg.reference.positions),
                             measured_position=list(msg.feedback.positions),
                             tracking_error=list(msg.error.positions),
                             arm_sim_stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)
        if old is not None and now-old>MAX_AGE:
            self.record({'event':'arm_callback_gap','age_s':now-old,'phase':self.phase(),
                         'cpu_run_queue':run_queue()})
        self.on_arm(msg)

    def grip(self,msg):
        now=time.monotonic()
        with self.lock:
            old=self.data.get('gripper_stamp');self.data['gripper_stamp']=now
            self.data['gripper_positions']=list(msg.feedback.positions)
            self.data['gripper_names']=list(msg.joint_names)
            self.data['gripper_names']=list(msg.joint_names)
        if old is not None and now-old>MAX_AGE:
            self.record({'event':'gripper_callback_gap','age_s':now-old,'phase':self.phase(),
                         'cpu_run_queue':run_queue()})

    def joints(self,msg):
        names=[f'joint_{i}' for i in range(1,6)]
        velocity=dict(zip(msg.name,msg.velocity))
        values=[velocity[n] for n in names] if all(n in velocity for n in names) else []
        effort=dict(zip(msg.name,msg.effort))
        wrench=[effort[n] for n in names] if all(n in effort and math.isfinite(effort[n]) for n in names) else []
        with self.lock:self.data.update(joint_stamp=time.monotonic(),joint_velocity=values,
                                       joint_wrench=wrench,
                                       joint_sim_stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)

    def snapshot(self):
        with self.lock:return dict(self.data)

    def wait_initial(self,timeout=10.):
        start=time.monotonic()
        while time.monotonic()-start<timeout:
            data=self.snapshot()
            if all(data.get(key) is not None for key in ('arm_stamp','gripper_stamp','joint_stamp')):
                return
            time.sleep(.1)
        raise RuntimeError('Initial arm, gripper, and joint feedback did not arrive within 10 s.')

    def log_other_stale(self,phase):
        data=self.snapshot();now=time.monotonic()
        for key in ('gripper_stamp','joint_stamp'):
            stamp=data.get(key)
            if stamp is None or now-stamp>MAX_AGE:
                self.record({'event':'stale_'+key.replace('_stamp','')+'_sample',
                             'age_s':None if stamp is None else now-stamp,
                             'phase':phase,'cpu_run_queue':run_queue()})

    def ensure(self,moving,phase):
        return ensure_arm(self.snapshot,moving,phase,self.record)

    def close(self):
        self.executor.shutdown(timeout_sec=3.)
        self.thread.join(timeout=3.)
        self.executor.remove_node(self.node);self.node.destroy_node()
        self.on_arm=None
        self.phase=None
