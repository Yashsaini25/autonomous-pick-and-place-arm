"""Resume the private wrist grid using two bounded, independent preview shards."""
import argparse
import csv
import math
from xml.etree import ElementTree as ET
from moveit.core.robot_model import RobotModel
from wrist_preview import HERE, ROLL, BASE_ARM, Six, Private, tf_pose, w, p, h, np


class Fast(Private):
    def case(self,x,y,yaw,seeds):
        scene,cube,support=w.fixture(self.shared,x,y,yaw)
        tf=h.pose_transform(cube.pose)
        local=p.local_scene(scene,self.model)
        finalists=0
        deepest='no aligned IK'
        for i in (0,1,3,2):
            a=yaw+90*i
            for step in (0,.75,-.75):
                rad=math.radians(a+step)
                axis=np.array([math.cos(rad),math.sin(rad),0.])
                seen=[]
                for seed in seeds:
                    q=self.kin.solve(tf[:3,3],None,seed,35,closing_axis=axis)
                    xyz,_,_,_,closing,_=self.kin.fk(q,True)
                    if (np.linalg.norm(xyz-tf[:3,3])>.00015 or closing@axis<math.cos(math.radians(1))
                            or any(max(abs(q-v))<.04 for v in seen)):
                        continue
                    seen.append(q)
                    if deepest=='no aligned IK':deepest='aligned IK only'
                    if not p.clear(local,self.state(q)):continue
                    deepest='clear open contact; no verified approach'
                    grasp=self.close(q,axis,tf,i%2)
                    if not grasp:continue
                    arm,_,_,metrics=grasp
                    path=self.along(arm,axis,0,0)
                    if not self.sampled_open(local,path):continue
                    finalists+=1
                    deepest='contact geometry only'
                    try:self.lift_and_close(scene,cube,support,grasp)
                    except RuntimeError:
                        if finalists>=2:return [deepest,'','','','','']
                        continue
                    if self.connect(local,np.r_[w.INITIAL,0.],path[-1]):
                        self.warm=arm
                        return ['pass',math.degrees(arm[-1]),*[m[0] for m in metrics],*[m[1] for m in metrics]]
                    deepest='lift checked; no sampled ready transit'
                    if finalists>=2:return [deepest,'','','','','']
        return [deepest,'','','','','']


def main(part):
    node=p.ResetPickStart('private_wrist_grid_'+str(part))
    fk=h.read_tool_pose; names=p.ARM
    try:
        study=Fast(node)
        # Match the prior workspace fixtures. The new destination exists
        # only in the live scene, not in these comparison scenes.
        world=study.shared.world
        world.collision_objects=[o for o in world.collision_objects if o.id!='place_cube_support_01']
        path=HERE/'private_wrist_roll.urdf';xml=ET.parse(path).getroot()
        srdf=h.SRC/'six_dof_robot_moveit_config/config/Robotic Arm Assembly.srdf'
        study.model=RobotModel(str(path),str(srdf))
        j=study.base.joint_state;j.name=list(j.name)+[ROLL];j.position=list(j.position)+[0.]
        j.velocity=[];j.effort=[]
        study.kin=Six(xml,study.base);study.upper=study.kin.high.copy()
        p.ARM=BASE_ARM+[ROLL]
        h.read_tool_pose=lambda call,state:tf_pose(study.kin.transforms(p.joint_values(state))[h.TOOL_LINK])
        sites=[('saved',*w.SUPPORT_XY)]
        for ri,r in enumerate((.125,.155,.185),1):
            for ai,az in enumerate((56,67,78),1):
                a=math.radians(az);sites.append((f'R{ri}A{ai}',r*math.cos(a),r*math.sin(a)))
        done={}
        with (HERE/'raw'/'private_wrist_screen.csv').open(newline='') as f:
            for line in csv.DictReader(f):
                if line['result']=='pass':
                    done[(line['site'],int(line['cube_yaw_deg']))]=line
        with (HERE/'raw'/f'private_wrist_grid_{part}.csv').open('x',newline='') as f:
            writer=csv.writer(f,lineterminator='\n')
            cols='site x_m y_m cube_yaw_deg result wrist_roll_deg pad1_deg pad2_deg edge1_mm edge2_mm'.split()
            writer.writerow(cols)
            for site,x,y in sites[part::2]:
                study.warm=None
                for yaw in range(-45,46,5):
                    prior=done.get((site,yaw))
                    if prior:row=[prior[k] for k in cols]
                    else:
                        seeds=[np.r_[study.seed,math.radians(a)] for a in (0,55,-55)]
                        if study.warm is not None:seeds.insert(0,study.warm)
                        row=[site,x,y,yaw,*study.case(x,y,yaw,seeds)]
                    writer.writerow(row);f.flush();print('WRIST',row,flush=True)
    finally:
        p.ARM=names;h.read_tool_pose=fk;node.destroy_node()


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('part',type=int,choices=(0,1));args=parser.parse_args()
    w.rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    try:main(args.part)
    finally:w.rclpy.shutdown()
