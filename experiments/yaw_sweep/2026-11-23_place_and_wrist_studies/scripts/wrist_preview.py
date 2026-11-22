"""Private six-axis wrist feasibility study, without controller or MoveIt actions."""
import csv
import math
from copy import deepcopy
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(1, str(HERE.parent))
from xml.etree import ElementTree as ET

from moveit.core.robot_model import RobotModel
import workspace_preview as w
from place_trials import tf_pose
from robot_arm_control.validate_local_grasps import Kinematics

np=w.np; p=w.p; h=w.held
ROLL='preview_wrist_roll'
BASE_ARM=p.ARM.copy()


def private_urdf():
    xml=ET.parse(h.SRC/'six_dof_robot_description/urdf/robot_fourbar_moveit.urdf')
    root=xml.getroot()
    pivot=np.array([-.009400889555118164,0.,.01325])
    for joint in root.findall('joint'):
        parent=joint.find('parent')
        if parent.get('link')=='link_5':
            parent.set('link','preview_gripper_carrier')
            origin=joint.find('origin')
            origin.set('xyz',' '.join(str(v) for v in p.vector(origin.get('xyz'))-pivot))
    ET.SubElement(root,'link',name='preview_gripper_carrier')
    roll=ET.SubElement(root,'joint',name=ROLL,type='revolute')
    ET.SubElement(roll,'origin',xyz=' '.join(str(v) for v in pivot),rpy='0 0 0')
    ET.SubElement(roll,'parent',link='link_5')
    ET.SubElement(roll,'child',link='preview_gripper_carrier')
    ET.SubElement(roll,'axis',xyz='0 -1 0')
    ET.SubElement(roll,'limit',lower=str(-math.pi/2),upper=str(math.pi/2),effort='1',velocity='0.5')
    path=HERE/'private_wrist_roll.urdf'
    if not path.exists():
        with path.open('xb') as out:xml.write(out,encoding='utf-8',xml_declaration=True)
    return path,root


class Six(Kinematics):
    def __init__(self,xml,state):
        super().__init__(xml,state)
        self.names.append(ROLL)
        self.low=np.r_[self.low,-math.pi/2];self.high=np.r_[self.high,math.pi/2]
        self.high[1]=math.radians(41.96)

    def solve(self,target,direction,seed,iterations,*,closing_axis=None):
        q=np.clip(seed,self.low,self.high)
        def task(q):
            x,d,J,Jd,cl,Jc=self.fk(q,True)
            if closing_axis is not None:
                return np.r_[target-x,.10*(closing_axis-cl)],np.vstack((J,.10*Jc))
            return np.r_[target-x,.2*(direction-d)],np.vstack((J,.2*Jd))
        for _ in range(min(iterations,75)):
            e,J=task(q);cost=e@e
            if cost<1e-16:break
            step=np.zeros(6);free=np.ones(6,bool)
            for _ in range(6):
                j=J[:,free]
                step[free]=np.linalg.solve(j.T@j+1e-6*np.eye(free.sum()),j.T@e)
                blocked=((q<=self.low+1e-8)&(step<0))|((q>=self.high-1e-8)&(step>0))
                if not any(blocked&free):break
                step[blocked]=0.;free[blocked]=False
            step*=min(1.,.25/max(abs(step).max(),1e-10))
            for alpha in (1.,.5,.25,.1):
                trial=np.clip(q+alpha*step,self.low,self.high)
                err,_=task(trial)
                if err@err<cost-1e-15:
                    q=trial;break
            else:break
        return q


class Private(w.Study):
    def connect(self,local,start,end):
        """Bounded bidirectional joint-space search; every edge is sampled."""
        rng=np.random.default_rng(171)
        def clear(q):return p.clear(local,self.state(q))
        def edge(a,b):
            n=max(1,math.ceil(max(abs(b-a))/.025))
            return all(clear(q) for q in np.linspace(a,b,n+1))
        if not clear(start) or not clear(end):return False
        if edge(start,end):return True
        a,b=[start],[end]
        for _ in range(220):
            q=rng.uniform(self.kin.low,self.kin.high) if rng.random()<.85 else b[0]
            near=min(a,key=lambda v:np.linalg.norm(v-q));delta=q-near
            nxt=near+delta*min(1,.24/max(np.linalg.norm(delta),1e-12))
            if edge(near,nxt):
                a.append(nxt)
                near_b=min(b,key=lambda v:np.linalg.norm(v-nxt))
                if edge(near_b,nxt):return True
            a,b=b,a
        return False

    def case(self,x,y,yaw,local_seeds):
        scene,cube,support=w.fixture(self.shared,x,y,yaw)
        ct=h.pose_transform(cube.pose);local=p.local_scene(scene,self.model)
        deepest='no aligned IK'
        # First screen closure at the contact state. Most candidates can be
        # rejected here before solving and checking the full approach.
        for face_heading in (yaw,yaw+90,yaw-90,yaw+180):
            face=0 if face_heading in (yaw,yaw+180) else 1
            for adjustment in (.5,-.5,0.):
                rad=math.radians(face_heading+adjustment)
                axis=np.array([math.cos(rad),math.sin(rad),0.])
                used=[]
                for seed in local_seeds:
                    q=self.kin.solve(ct[:3,3],None,seed,40,closing_axis=axis)
                    pt,_,_,_,jaw,_=self.kin.fk(q,True)
                    if (np.linalg.norm(pt-ct[:3,3])>.00015 or jaw@axis<math.cos(math.radians(1))
                            or any(max(abs(q-v))<.025 for v in used)):continue
                    used.append(q)
                    if deepest=='no aligned IK':deepest='aligned IK only'
                    if not p.clear(local,self.state(q)):continue
                    if deepest in ('no aligned IK','aligned IK only'):
                        deepest='clear open contact; no verified approach'
                    closed=self.close(q,axis,ct,face)
                    if closed is None:continue
                    arm,_,_,metrics=closed
                    path=self.along(arm,axis,0,0)
                    if not self.sampled_open(local,path):continue
                    deepest='contact geometry only'
                    try:self.lift_and_close(scene,cube,support,closed)
                    except RuntimeError:continue
                    if not self.connect(local,np.r_[w.INITIAL,0.],path[-1]):
                        deepest='lift checked; no sampled ready transit'
                        continue
                    return ['pass',math.degrees(arm[-1]),*[m[0] for m in metrics],*[m[1] for m in metrics]]
        return [deepest,'','','','','']


def main():
    node=p.ResetPickStart('private_wrist_preview')
    original=p.ARM
    fk=h.read_tool_pose
    try:
        study=Private(node);path,xml=private_urdf()
        srdf=h.SRC/'six_dof_robot_moveit_config/config/Robotic Arm Assembly.srdf'
        study.model=RobotModel(str(path),str(srdf))
        j=study.base.joint_state
        j.name=list(j.name)+[ROLL];j.position=list(j.position)+[0.]
        j.velocity=[];j.effort=[]
        study.kin=Six(xml,study.base);study.upper=study.kin.high.copy()
        p.ARM=BASE_ARM+[ROLL]
        h.read_tool_pose=lambda call,state:tf_pose(study.kin.transforms(p.joint_values(state))[h.TOOL_LINK])
        sites=[('saved',*w.SUPPORT_XY)]
        for ri,r in enumerate((.125,.155,.185),1):
            for ai,az in enumerate((56,67,78),1):
                ang=math.radians(az);sites.append((f'R{ri}A{ai}',r*math.cos(ang),r*math.sin(ang)))
        with (HERE/'raw'/'private_wrist_screen.csv').open('x',newline='') as f:
            writer=csv.writer(f,lineterminator='\n')
            writer.writerow('site x_m y_m cube_yaw_deg result wrist_roll_deg pad1_deg pad2_deg edge1_mm edge2_mm'.split())
            for site,x,y in sites:
                seeds=[np.r_[study.seed,math.radians(roll)] for roll in (0,55,-55)]
                for yaw in range(-45,46,5):
                    result=study.case(x,y,yaw,seeds)
                    writer.writerow([site,x,y,yaw,*result]);f.flush()
                    print('WRIST',site,yaw,result,flush=True)
    finally:
        p.ARM=original;h.read_tool_pose=fk
        node.destroy_node()


if __name__=='__main__':
    w.rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    try:main()
    finally:w.rclpy.shutdown()
