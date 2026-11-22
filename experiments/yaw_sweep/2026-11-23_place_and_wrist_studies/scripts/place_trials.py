"""Approved Gazebo place trials. Never send a controller goal from preview mode."""
import argparse
import csv
import math
import subprocess
import threading
from copy import deepcopy
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(1, str(HERE.parent))

from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint
from moveit_msgs.srv import ApplyPlanningScene
from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport import Node as GazeboNode

from batch3 import Batch3, require
from preview import INITIAL, SUPPORT_XY, candidates, held, np, p, rclpy, set_yaw, yaw_of
from run import runner

DEST = 'place_cube_support_01'
XY = (.135, .070)
SIZE = np.array([.060,.060,.040])
PICK_YAWS = (-4.,-3.,-2.5,-2.,-3.)
FIELDS = ('trial target_pick_yaw_deg pick_xyz_m pick_yaw_deg pick_jaw_yaw_deg pick_relative_yaw_deg '
          'first_rise_mm total_rise_mm release_cube_yaw_deg release_jaw_yaw_deg release_relative_yaw_deg '
          'release_clearance_mm final_xyz_m final_yaw_deg dx_mm dy_mm dz_mm xy_error_mm yaw_error_deg '
          'footprint_margin_mm outcome notes').split()


def cli(service,req,request_type):
    result=subprocess.run(['gz','service','-s','/world/empty/'+service,'--reqtype',request_type,
                           '--reptype','gz.msgs.Boolean','--timeout','5000','--req',req],
                          capture_output=True,text=True,check=True,timeout=9)
    require('data: true' in result.stdout, f'Gazebo {service} rejected')


def object_pose(name):
    gz=GazeboNode();out=[];ready=threading.Event()
    def cb(msg):
        for ent in msg.pose:
            if ent.name==name:
                pose=Pose()
                for a in ('x','y','z'):setattr(pose.position,a,getattr(ent.position,a))
                for a in ('x','y','z','w'):setattr(pose.orientation,a,getattr(ent.orientation,a))
                out.append(pose);ready.set();break
    topic='/world/empty/pose/info'
    gz.subscribe(Pose_V,topic,cb)
    try:
        require(ready.wait(5),f'Gazebo pose unavailable for {name}')
        return out[-1]
    finally:
        gz.unsubscribe(topic)


def destination(scene):
    s=deepcopy(next(o for o in scene.world.collision_objects if o.id==held.SUPPORT_ID))
    s.id=DEST;s.pose.position.x,s.pose.position.y=XY;s.pose.position.z=.020
    s.primitives[0].dimensions=SIZE.tolist()
    s.operation=CollisionObject.ADD
    return s


def ensure_destination(node):
    from json import dumps
    current=node.scene()
    dest=destination(current)
    existing=next((o for o in current.world.collision_objects if o.id==DEST),None)
    if existing is not None:
        held._check_box(existing,tuple(SIZE))
        require(np.allclose(held.pose_transform(dest.pose),held.pose_transform(existing.pose)),
                'Existing destination differs from approved pose')
    try: measured=object_pose(DEST)
    except RuntimeError:
        # Verify the world pose stream itself is healthy before interpreting absence.
        held.read_gazebo_poses()
        sdf=f"""<sdf version="1.8"><model name="{DEST}"><static>true</static>
<pose>{XY[0]} {XY[1]} 0.020 0 0 0</pose><link name="support"><collision name="box">
<geometry><box><size>0.060 0.060 0.040</size></box></geometry></collision>
<visual name="box"><geometry><box><size>0.060 0.060 0.040</size></box></geometry></visual>
</link></model></sdf>"""
        cli('create',f'sdf: {dumps(sdf)} name: "{DEST}" allow_renaming: false','gz.msgs.EntityFactory')
        measured=object_pose(DEST)
    require(np.allclose(held.pose_transform(dest.pose),held.pose_transform(measured),atol=.00005),
            'Destination pose mismatch in Gazebo')
    if existing is None:
        req=ApplyPlanningScene.Request()
        req.scene.is_diff=True;req.scene.robot_state.is_diff=True
        req.scene.world.collision_objects=[dest]
        require(node.call(ApplyPlanningScene,'/apply_planning_scene',req).success,'MoveIt rejected destination')
    now=node.scene()
    actual=next(o for o in now.world.collision_objects if o.id==DEST)
    held._check_box(actual,tuple(SIZE))
    require(np.allclose(held.pose_transform(actual.pose),held.pose_transform(measured),atol=.00005),
            'Destination pose mismatch between the scenes')
    print('DESTINATION VERIFIED',XY,SIZE.tolist(),flush=True)


def extent_and_gap(pose):
    tf=held.pose_transform(pose)
    half=np.abs(tf[:3,:3])@np.full(3,.01)
    margin=SIZE[:2]/2-abs(tf[:2,3]-XY)-half[:2]
    return float(np.min(margin)),float(tf[2,3]-half[2]-.04)


def tf_pose(tf):
    obj=Pose()
    obj.position.x,obj.position.y,obj.position.z=tf[:3,3]
    m=tf[:3,:3]
    # Pick a numerically stable quaternion component, including near 180 degrees.
    w=math.sqrt(max(0.,1+np.trace(m)))/2
    if w>1e-6:
        x,y,z=(m[2,1]-m[1,2])/(4*w),(m[0,2]-m[2,0])/(4*w),(m[1,0]-m[0,1])/(4*w)
    else:
        eig,v=np.linalg.eig(m)
        x,y,z=np.real(v[:,np.argmin(abs(eig-1))]);w=0.
    obj.orientation.x,obj.orientation.y,obj.orientation.z,obj.orientation.w=np.array([x,y,z,w])/np.linalg.norm([x,y,z,w])
    return obj


def folded(delta):
    return (delta+45)%90-45


class Place(Batch3):
    def arm(self,state):
        vals=p.joint_values(state)
        return np.array([vals[name] for name in p.ARM])

    def tool(self,state):
        return self.kin.transforms(p.joint_values(state))[held.TOOL_LINK]

    def placed(self,layout):
        margin,gap=extent_and_gap(layout[held.CUBE_ID])
        require(margin>=0 and abs(gap)<.0002,'Cube did not settle inside destination footprint')

    def check_fixture(self):
        require(np.allclose(held.pose_transform(object_pose(DEST)),
                            held.pose_transform(self.objects[DEST].pose),atol=.00005),
                'Destination changed in Gazebo')

    def transit(self, snapshot, local, goal_q, cube, attached=None):
        request=MoveGroup.Goal()
        request.planning_options.plan_only=True
        scene_diff=request.planning_options.planning_scene_diff
        scene_diff.is_diff=True
        scene_diff.robot_state.is_diff=True
        obstacle=deepcopy(cube)
        obstacle.operation=CollisionObject.REMOVE if attached else CollisionObject.ADD
        scene_diff.world.collision_objects=[obstacle]
        if DEST in self.objects:
            d=deepcopy(self.objects[DEST]);d.operation=CollisionObject.ADD
            scene_diff.world.collision_objects.append(d)
        req=request.request;req.group_name='arm';req.pipeline_id='ompl'
        req.start_state=deepcopy(snapshot)
        if attached:req.start_state.attached_collision_objects=[attached]
        req.allowed_planning_time=5.;req.num_planning_attempts=2
        req.max_velocity_scaling_factor=.2;req.max_acceleration_scaling_factor=.4
        req.goal_constraints=[Constraints(joint_constraints=[
            JointConstraint(joint_name=n,position=float(q),tolerance_above=.0004,
                            tolerance_below=.0004,weight=1.)
            for n,q in zip(p.ARM,goal_q)])]
        def inspect(q):
            state=p.state_at(snapshot,q)
            if attached:state.attached_collision_objects=[attached]
            require(np.all(q>=self.kin.low-1e-7) and np.all(q<=self.kin.high+1e-7)
                    and p.clear(local,state),'Predicted transit collision or joint limit')
        result=self.node.action(MoveGroup,'/move_action',request).result
        require(not result.executed_trajectory.joint_trajectory.points,'Plan-only request reported execution')
        path=result.planned_trajectory.joint_trajectory
        require(result.error_code.val==1 and path.points and path.joint_names==p.ARM,
                f'No valid transit, MoveIt {result.error_code.val}')
        actual=path.points[-1].positions
        require(max(abs(actual-goal_q))<.0005,'Transit endpoint outside tolerance')
        p.replay(path,inspect,.5,1.)
        for q in np.linspace(actual,goal_q,7):inspect(q)
        return path

    def carried_plan(self,state,measured):
        cube=deepcopy(self.objects[held.CUBE_ID]);cube.pose=measured[held.CUBE_ID]
        attached,rel=p.attach_to_grasp(cube,tf_pose(self.tool(state)))
        local=p.local_scene(self.scene,self.model,carrying=True)
        start=self.arm(state)
        why=[]
        for z in (.076,.085,.095):
            for angle in (-36.,-35.,-37.,-34.,-38.,-33.,-39.,-32.,-40.):
                rad=math.radians(angle);axis=np.array([math.cos(rad),math.sin(rad),0.])
                try:
                    q=start.copy()
                    descent=[]
                    for gap_target in np.linspace(z-.05,.0007,round((z-.0505)/.001)+1):
                        target_z=.05+gap_target
                        target=np.array([*XY,target_z])
                        for _ in range(4):
                            q=self.kin.solve(target,None,q,80,closing_axis=axis)
                            tf=self.tool(p.state_at(state,q))@rel
                            half_z=np.abs(tf[2,:3])@np.full(3,.01)
                            target+=np.array([XY[0]-tf[0,3],XY[1]-tf[1,3],
                                             .04+half_z+gap_target-tf[2,3]])
                        a=p.state_at(state,q);a.attached_collision_objects=[attached]
                        point,_,_,_,actual,_=self.kin.fk(q,True)
                        require(np.linalg.norm(point-target)<.00018 and actual@axis>=math.cos(math.radians(1)),
                                'Place IK missed target')
                        require(p.clear(local,a),'Predicted collision at place waypoint')
                        margin,gap=extent_and_gap(tf_pose(tf))
                        require(margin>=.001 and gap>.0002,'Place waypoint lacks footprint or clearance')
                        descent.append(q)
                    release_margin,release_gap=extent_and_gap(tf_pose(tf))
                    require(.0002<=release_gap<=.003,'Place release gap outside 0.2–3 mm')
                    def inspect(q):
                        a=p.state_at(state,q);a.attached_collision_objects=[attached]
                        margin,gap=extent_and_gap(tf_pose(self.tool(a)@rel))
                        require(np.all(q>=self.kin.low-1e-7) and np.all(q<=self.kin.high+1e-7) and
                                p.clear(local,a) and margin>=.001 and gap>.0002,
                                'Predicted collision or clearance failure at descent sample')
                    downward=p.timed_path(descent,p.ARM,20.)
                    p.replay(downward,inspect,.07,.25)
                    trip=self.transit(state,local,descent[0],cube,attached)
                    return trip,downward
                except RuntimeError as err:
                    if str(err) not in why:why.append(str(err))
        raise RuntimeError('No checked carrying and lowering route: '+'; '.join(why))

    def opening(self,state,layout):
        cube=deepcopy(self.objects[held.CUBE_ID]);cube.pose=layout[held.CUBE_ID]
        scene=deepcopy(self.scene);next(o for o in scene.world.collision_objects if o.id==cube.id).pose=cube.pose
        local=p.local_scene(scene,self.model)
        for f in ('finger_1','finger_2'):local.allowed_collision_matrix.set_entry(f,cube.id,True)
        j=p.joint_values(state)
        arm=self.arm(state)
        path=p.timed_path([[j[n] for n in p.GRIPPER],[self.jaw(1.)[n] for n in p.GRIPPER]],p.GRIPPER,4.)
        def inspect(q):
            sample=p.state_at(state,arm,dict(zip(p.GRIPPER,q)))
            require(p.clear(local,sample) and min(p.finger_gaps(self.kin,sample,held.pose_transform(cube.pose)))>=-.001,
                    'Predicted placement opening collision')
        p.replay(path,inspect,.5,1.)
        # Use the base stage; Batch 3's release hook is only for the pick support.
        return super(Batch3,self).stage('open at destination',path,layout,gripper=True)

    def return_ready(self,state,layout):
        scene=deepcopy(self.scene);cube=next(o for o in scene.world.collision_objects if o.id==held.CUBE_ID)
        cube.pose=layout[held.CUBE_ID]
        local=p.local_scene(scene,self.model)
        start=self.arm(state);p0,d,*_=self.kin.fk(start);knots=[start]
        for height in np.linspace(.001,.020,20):
            target=p0+[0,0,height];q=self.kin.solve(target,d,knots[-1],80)
            require(np.linalg.norm(self.kin.fk(q)[0]-target)<.00015,'Destination escape IK failed')
            knots.append(q)
        escape=p.timed_path(knots,p.ARM,10.)
        def inspect(q):
            require(np.all(q>=self.kin.low-1e-7) and np.all(q<=self.kin.high+1e-7)
                    and p.clear(local,p.state_at(state,q)), 'Predicted destination escape collision')
        p.replay(escape,inspect,.07,.25)
        ret=self.transit(p.state_at(state,knots[-1]),local,np.array(INITIAL),cube)
        actual,_=self.stage('escape above destination',escape,layout)
        self.stage('return from destination to ready',ret,layout)
        require(max(abs(self.arm(self.state())-INITIAL))<.002,'Destination return failed to settle at ready')

    def reset_source(self,yaw,offset,strict=True):
        current=self.state();j=p.joint_values(current)
        require(max(abs(self.arm(current)-INITIAL))<.002 and max(abs(j[x]) for x in p.GRIPPER)<.01,
                'Robot must be ready before cube reset')
        x,y=SUPPORT_XY;x+=offset
        if offset:
            scene=runner.read_scene(self.node,self.scene);virtual=self.measure()
            cube=virtual[held.CUBE_ID];cube.position.x=x;cube.position.y=y;cube.position.z=.05
            set_yaw(cube,yaw)
            try:p.plan_pick(self.node,scene,virtual,self.seed,self.jaw)
            except RuntimeError as e:
                if not str(e).startswith('No valid measured-pose pick'):raise
                x-=offset
                print('1 mm offset rejected by preview; using saved center',flush=True)
        a=math.radians(yaw)/2
        cli('set_pose',f'name: "{held.CUBE_ID}" position {{ x: {x} y: {y} z: 0.05 }} '
            f'orientation {{ z: {math.sin(a)} w: {math.cos(a)} }}','gz.msgs.Pose')
        layout=self.ready()
        tf=held.pose_transform(layout[held.CUBE_ID])
        require(np.linalg.norm(tf[:3,3]-[x,y,.05])<.0001 and abs(folded(yaw_of(tf)-yaw))<.1,
                'Unexpected pickup cube pose after reset')
        return layout

    def trial_place(self,row,yaw,offset,*,verified_layout=None):
        self.check_fixture()
        layout=verified_layout if verified_layout is not None else self.reset_source(yaw,offset)
        scene=runner.read_scene(self.node,self.scene)
        candidates_found=[(m,plan) for m,plan in candidates(self.node,scene,layout,self.seed,self.jaw) if plan]
        if not candidates_found:
            row['outcome']='no valid grasp';return
        _,plan=max(candidates_found,key=lambda v:(min(v[0]['edge_dist_f1_mm'],v[0]['edge_dist_f2_mm']),
                                                  -max(v[0]['pad_angle_f1'],v[0]['pad_angle_f2'])))
        stages=plan['stages']
        _,pre=self.stage('place trial transit to pre-grasp',stages['transit'],layout)
        state,before=self.stage('place trial descent',stages['descent'],pre)
        c=held.pose_transform(before[held.CUBE_ID]);tool=self.tool(state)
        offset=np.array(plan['grasp_xyz_m'])-np.array(plan['cube_xyz_m'])
        require(np.linalg.norm(c[:3,3]+offset-tool[:3,3])<.0004,'Unexpected pick endpoint')
        row.update(pick_xyz_m=c[:3,3].tolist(),pick_yaw_deg=yaw_of(c),pick_jaw_yaw_deg=yaw_of(tool),
                   pick_relative_yaw_deg=folded(yaw_of(c)-yaw_of(tool)))
        state,closed=self.stage('place trial close',stages['close'],before,gripper=True)
        require(abs(self.clearance(closed))<.00015,'Cube displaced off its seat during close')
        scene=runner.read_scene(self.node,self.scene)
        bounds=self.kin.high.copy();bounds[1]=min(bounds[1],math.radians(42))
        path,_,_=p.plan_initial_lift(scene,self.model,self.kin,held.read_tool_pose(self.node.call,scene.robot_state),closed,bounds)
        state,raised=self.stage('place trial 5 mm lift',path,closed)
        first=raised[held.CUBE_ID].position.z-closed[held.CUBE_ID].position.z
        row['first_rise_mm']=first*1000
        if first<.004:
            row['outcome']='failed first lift';self.recover();return
        scene=runner.read_scene(self.node,self.scene)
        path,_=held.plan_vertical_move(scene,self.model,self.kin,held.read_tool_pose(self.node.call,scene.robot_state),raised,.020)
        state,raised=self.stage('place trial 20 mm lift',path,raised)
        rise=raised[held.CUBE_ID].position.z-closed[held.CUBE_ID].position.z
        row['total_rise_mm']=rise*1000
        if abs(rise-first-.020)>.0015 or np.linalg.norm(self.tool(state)[:3,3]-runner.position(raised[held.CUBE_ID]))>.0007:
            row['outcome']='failed full lift';self.recover();return
        trip,lower=self.carried_plan(state,raised)
        # Confirm the cube stays in the measured rigid relationship at transfer endpoint.
        ref=np.linalg.solve(self.tool(state),held.pose_transform(raised[held.CUBE_ID]))
        state,arrived=self.stage('transfer to destination',trip,raised)
        actual=np.linalg.solve(self.tool(state),held.pose_transform(arrived[held.CUBE_ID]))
        require(np.linalg.norm(actual[:3,3]-ref[:3,3])<.0005,'Cube slipped during transfer')
        # Replan after arrival when the holding transform changes beyond the path's modeled buffer.
        require(np.linalg.norm(actual[:3,:3]-ref[:3,:3])<.015,'Cube rotated unexpectedly in transfer')
        actual_cube=deepcopy(self.objects[held.CUBE_ID]);actual_cube.pose=arrived[held.CUBE_ID]
        measured_attachment,_=p.attach_to_grasp(actual_cube,tf_pose(self.tool(state)))
        local=p.local_scene(self.scene,self.model,carrying=True)
        descent_start=deepcopy(state)
        def verify_lower(q):
            sample=p.state_at(descent_start,q)
            sample.attached_collision_objects=[measured_attachment]
            margin,gap=extent_and_gap(tf_pose(self.tool(sample)@actual))
            require(p.clear(local,sample) and margin>=.001 and gap>.0002,
                    'Measured transfer pose makes descent unsafe')
        p.replay(lower,verify_lower,.07,.25)
        state,released_from=self.stage('lower to destination release clearance',lower,arrived)
        release_cube=released_from[held.CUBE_ID];rt=held.pose_transform(release_cube);tt=self.tool(state)
        margin,gap=extent_and_gap(release_cube)
        row.update(release_cube_yaw_deg=yaw_of(rt),release_jaw_yaw_deg=yaw_of(tt),
                   release_relative_yaw_deg=folded(yaw_of(rt)-yaw_of(tt)),release_clearance_mm=gap*1000)
        require(margin>=.001 and .0002<=gap<=.003,'Unexpected destination release footprint or clearance')
        state,settled=self.opening(state,released_from)
        self.placed(settled)
        pose=settled[held.CUBE_ID];fp,unused=extent_and_gap(pose)
        x,y,z=runner.position(pose);dx,dy,dz=1000*(np.array([x,y,z])-[*XY,.05])
        row.update(final_xyz_m=[x,y,z],final_yaw_deg=yaw_of(held.pose_transform(pose)),
                   dx_mm=dx,dy_mm=dy,dz_mm=dz,xy_error_mm=math.hypot(dx,dy),
                   yaw_error_deg=folded(yaw_of(held.pose_transform(pose))-yaw_of(rt)),footprint_margin_mm=1000*fp)
        self.return_ready(state,settled)
        row['outcome']='pass' if math.hypot(dx,dy)<=2 else 'placement XY error'


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--run',action='store_true')
    args=parser.parse_args()
    node=p.ResetPickStart('place_stage_trials')
    stage=None
    try:
        stage=Place(node)
        stage.ready()
        if not args.run:
            hypothetical=deepcopy(stage.scene)
            dest=destination(hypothetical)
            hypothetical.world.collision_objects.append(dest)
            stage.scene=hypothetical
            stage.objects[DEST]=dest
            layout=stage.measure()
            # Load a reference held pose 25 mm above the pickup and evaluate transfer before setup.
            pose=layout[held.CUBE_ID]
            pose.position.x,pose.position.y=SUPPORT_XY;pose.position.z=.05;set_yaw(pose,-4.)
            pick=p.plan_pick(node,hypothetical,layout,stage.seed,stage.jaw)
            q=pick['stages']['extra_lift'].points[-1].positions
            grip=stage.jaw(pick['gripper_contact_opening'])
            grasp=p.state_at(hypothetical.robot_state,pick['stages']['descent'].points[-1].positions,grip)
            raised=p.state_at(hypothetical.robot_state,q,grip)
            ct=stage.tool(raised)@np.linalg.solve(stage.tool(grasp),held.pose_transform(pose))
            layout[held.CUBE_ID]=tf_pose(ct)
            t,d=stage.carried_plan(raised,layout)
            print('PREVIEW PASS',p.time_seconds(t.points[-1]),p.time_seconds(d.points[-1]),flush=True)
            return
        ensure_destination(node)
        stage.transport.unsubscribe('/world/empty/pose/info')
        stage=Place(node)
        with (HERE/'raw'/'place_results.csv').open('x',newline='') as f:
            wr=csv.DictWriter(f,FIELDS,lineterminator='\n');wr.writeheader();f.flush()
            for i,yaw in enumerate(PICK_YAWS,1):
                row=dict(trial=i,target_pick_yaw_deg=yaw,notes='')
                print('TRIAL',i,yaw,flush=True)
                try:stage.trial_place(row,yaw,.001 if i==5 else 0.)
                except Exception as e:
                    row.setdefault('outcome','batch stopped');row['notes']=str(e);raise
                finally:
                    wr.writerow(row);f.flush();print('RESULT',row,flush=True)
    finally:
        if stage is not None:stage.transport.unsubscribe('/world/empty/pose/info')
        node.destroy_node()


if __name__=='__main__':
    rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    try:main()
    finally:rclpy.shutdown()
