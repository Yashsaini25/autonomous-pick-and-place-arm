"""Run existing measured pickup planning on private, hypothetical cube poses."""

import json
import math
import multiprocessing as mp
import time
from collections import defaultdict
from copy import deepcopy
from pathlib import Path

ROOT = Path(__file__).resolve().parent
import grasp_query as query
import preview
p, np, held, rclpy=preview.p, preview.np, preview.held, preview.rclpy
from robot_arm_control import reset_pick_start as reset, run_saved_pick as saved
from moveit_msgs.action import MoveGroup

CENTER=np.array(saved.PICK_CENTER[:2])
RADIAL=CENTER/np.linalg.norm(CENTER)
ACROSS=np.array([-RADIAL[1],RADIAL[0]])
YAWS=(-2.50,-1.56,-4.)
def verify(ok,message):
    if not ok: raise RuntimeError(message)

class PlanNode(reset.ResetPickStart):
    def __init__(self, tag):
        super().__init__('alignment_region_' + tag)
        self.plans = []

    def action(self,kind,name,goal,timeout=60.):
        verify(kind is MoveGroup and name=='/move_action' and goal.planning_options.plan_only,
                'Preview refused a non-planning action')
        goal.request.max_velocity_scaling_factor=.30
        goal.request.max_acceleration_scaling_factor=.60
        result=super().action(kind,name,goal,timeout=timeout)
        verify(not result.result.executed_trajectory.joint_trajectory.points,'MoveIt reported motion in plan-only mode')
        self.plans.append(result.result.error_code.val)
        return result


def validate_with_preclose(node,scene,measured,plan,jaw):
    model,kin=held.load_models(node.call,scene.robot_state)
    shared=deepcopy(scene)
    cube=next(obj for obj in shared.world.collision_objects if obj.id==held.CUBE_ID)
    cube.pose=deepcopy(measured[held.CUBE_ID])
    world=p.local_scene(shared,model)
    cube_tf=held.pose_transform(cube.pose)
    applied=jaw(1.-.025/1.14)
    initial=p.joint_values(scene.robot_state)
    q0=[initial[k] for k in p.ARM]
    for u in np.linspace(0,1,101):
        positions={k:initial[k]+u*(applied[k]-initial[k]) for k in p.GRIPPER}
        verify(p.clear(world,p.state_at(scene.robot_state,q0,positions)),'Pre-close ramp collides at saved start')
    minimum=math.inf
    counts={}
    for stage,velocity,acceleration in [('transit',.15,.60),('descent',.07,.25)]:
        path=plan['stages'][stage]
        def inspect(q):
            nonlocal minimum
            state=p.state_at(scene.robot_state,q,applied)
            verify(np.all(q>=kin.low-1e-7) and np.all(q<=kin.high+1e-7)
                and p.clear(world,state),f'Measured {stage} collides with held pre-close')
            minimum=min(minimum,*p.finger_gaps(kin,state,cube_tf))
        if stage=='transit':
            for factor in (1.,1.005,1.01,1.02,1.04,1.08,1.16,1.32,1.6,2.):
                trial=stretch(path,factor)
                try:
                    p.replay(trial,lambda q:None,velocity,acceleration)
                except RuntimeError as err:
                    if str(err)!='Timed path exceeds checked velocity or acceleration limits':
                        raise
                else:
                    path=trial
                    break
        counts[stage]=p.replay(path,inspect,velocity,acceleration)
        plan['stages'][stage]=path
    closure=p.local_scene(shared,model)
    for finger in ('finger_1','finger_2'):
        closure.allowed_collision_matrix.set_entry(finger,held.CUBE_ID,True)
    arm=plan['stages']['descent'].points[-1].positions
    target=jaw(plan['gripper_contact_opening'])
    close=p.timed_path([[applied[k] for k in p.GRIPPER],[target[k] for k in p.GRIPPER]],p.GRIPPER,4.)
    def inspect_closed(q):
        state=p.state_at(scene.robot_state,arm,dict(zip(p.GRIPPER,q,strict=True)))
        gaps=p.finger_gaps(kin,state,cube_tf)
        verify(p.clear(closure,state) and min(gaps)>=-.001,'Pre-closed starting aperture makes closure collide or penetrate too far')
        verify(min(gaps)>0. or max(gaps)<=.0002,'Pre-closed starting aperture makes one finger touch too early')
    counts['close_from_preclose']=p.replay(close,inspect_closed,.5,1.)
    plan['stages']['close']=close
    return dict(samples=counts,minimum_transit_and_descent_clearance_mm=1000*minimum)


def stretch(path,ratio):
    from rclpy.duration import Duration
    result=deepcopy(path)
    for point in result.points:
        stamp=point.time_from_start
        value=round((stamp.sec*10**9+stamp.nanosec)*ratio)
        point.time_from_start=Duration(nanoseconds=value).to_msg()
        point.velocities=[a/ratio for a in point.velocities]
        point.accelerations=[a/ratio**2 for a in point.accelerations]
    return result

def evaluate(node,scenario,measured,kin,seed,jaw):
    cube=measured[held.CUBE_ID]
    tf=held.pose_transform(cube)
    snapshot=deepcopy(scenario)
    target=next(obj for obj in snapshot.world.collision_objects if obj.id==held.CUBE_ID)
    target.pose=deepcopy(cube)
    base=snapshot.robot_state
    aligned,candidates=query.inspect_candidates(kin,base,seed,jaw,tf)
    found=dict(aligned_ik=aligned,full_preview=False,attempts=[])
    geometry=max(candidates,key=lambda x:x.rank,default=None)
    if geometry:
        metrics=geometry.metrics
        found['best_geometry']=dict(jaw_yaw_deg=metrics['jaw_axis_yaw'],
            relative_yaw_deg=math.remainder(preview.yaw_of(tf)-metrics['jaw_axis_yaw'],180),
            pad_angle_deg=geometry.pad_angle,edge_distance_mm=geometry.edge_distance,face=metrics['face'],heading=metrics['heading'])
    support=held.pose_transform(measured[held.SUPPORT_ID])
    footprint=np.abs(tf[:2,3]-support[:2,3])+np.abs(tf[:2,:3])@np.full(3,.01)
    margin=float(min(np.asarray(held.SUPPORT_SIZE[:2])/2-footprint))
    found['support_footprint_margin_mm']=1000*margin
    if margin<0:
        found['reason']='The cube must sit fully on the pickup support'
        return found
    if not candidates:
        found['reason']='No balanced candidate reached the closure geometry criteria'
        return found
    groups=defaultdict(list)
    for pick in candidates:
        groups[pick.original[:2]].append(pick)
    # The existing wrapper ranks by best passing heading. Evaluate groups by
    # their upper score, retaining the original IK order within each group.
    # Once a valid result cannot be outranked, lower groups are unnecessary.
    ranked=sorted(groups.values(),key=lambda g:max(q.rank for q in g),reverse=True)
    best=None
    original=p.grasp_candidates
    for group in ranked:
        high=max(q.rank[:2] + (-group[0].generator_order,) for q in group)
        if best and high<=best[0]:
            break
        key=group[0].original[:2]
        rec=dict(face=key[0],heading=key[1])
        found['attempts'].append(rec)
        code=len(node.plans)
        try:
            p.grasp_candidates=lambda *args: (q.original for q in group)
            plan=p.plan_pick(node,snapshot,measured,seed,jaw)
            validation=validate_with_preclose(node,snapshot,measured,plan,jaw)
        except (RuntimeError,ValueError,TimeoutError) as error:
            rec['rejection']=str(error)
        else:
            metrics=preview.metrics(kin,base,plan,tf,jaw)
            max_angle=max(metrics['pad_angle_f1'],metrics['pad_angle_f2'])
            min_edge=min(metrics['edge_dist_f1_mm'],metrics['edge_dist_f2_mm'])
            # Identical metric/timing ties are broken by first heading in
            # generation order, as in the original place-study selector.
            rank=(min_edge,-max_angle,-min(x.generator_order for x in group))
            rec['validation']=validation
            rec['pad_angle_deg']=max_angle
            rec['edge_distance_mm']=min_edge
            if not best or rank>best[0]:
                best=(rank,dict(jaw_yaw_deg=metrics['jaw_axis_yaw'],
                    relative_yaw_deg=math.remainder(preview.yaw_of(tf)-metrics['jaw_axis_yaw'],180),
                    pad_angle_deg=max_angle,edge_distance_mm=min_edge,face=key[0],heading=key[1],
                    descent_tilt_deg=plan['approach_tilt_deg'],validation=validation))
        finally:
            p.grasp_candidates=original
            rec['moveit_codes']=node.plans[code:]
    if best:
        found.update(full_preview=True,selected=best[1])
    else:
        found['reason']='No complete collision-checked pickup from the coordinated pre-close'
    return found

def worker(yaw):
    start=time.monotonic()
    tag=str(YAWS.index(yaw)+1)
    out=ROOT/f'grid_yaw_{tag}.jsonl'
    completed = set()
    if out.exists():
        for line in out.read_text().splitlines():
            row = json.loads(line)
            completed.add((row['radial_mm'], row['across_mm']))
    rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    node=PlanNode(tag)
    try:
        initial=node.scene()
        base_snapshot=deepcopy(initial)
        seed,jaw=p.load_pick_inputs()
        base=base_snapshot.robot_state=p.state_at(initial.robot_state,reset.INITIAL,jaw(1.))
        _,kin=held.load_models(node.call,base)
        kin.high[1]=min(kin.high[1],math.radians(41.96))
        original=held.read_gazebo_poses()
        with out.open('a') as output:
            for m in range(-6,7):
                for across in range(-3,4):
                    radial = m * .5
                    if (radial, across) in completed:
                        continue
                    available=int(next(l.split()[1] for l in Path('/proc/meminfo').read_text().splitlines()
                                       if l.startswith('MemAvailable:')))
                    verify(available>=1048576,'Available memory below 1 GiB during previews')
                    measured=deepcopy(original)
                    xy=CENTER+.001*(radial*RADIAL+across*ACROSS)
                    cube=measured[held.CUBE_ID]
                    cube.position.x,cube.position.y=xy
                    cube.position.z=.05
                    preview.set_yaw(cube,yaw)
                    clock=time.monotonic()
                    result=evaluate(node,base_snapshot,measured,kin,seed,jaw)
                    record=dict(yaw_deg=yaw,radial_mm=radial,across_mm=across,x_m=float(xy[0]),y_m=float(xy[1]),
                         wall_s=time.monotonic()-clock,**result)
                    output.write(json.dumps(record,allow_nan=False)+'\n')
                    output.flush()
                    print('GRID',yaw,radial,across,int(result['aligned_ik']),int(result['full_preview']),
                          round(record['wall_s'],1),flush=True)
        final=node.scene()
        stable=held.read_gazebo_poses()
        a,b=(p.joint_values(x.robot_state) for x in (initial,final))
        verify(final.world==initial.world and final.allowed_collision_matrix==initial.allowed_collision_matrix
             and max(abs(a[k]-b[k]) for k in p.ARM+p.GRIPPER)<=.001,'Live scene changed during preview')
        for name in original:
            a_pose, b_pose = original[name], stable[name]
            a_tf, b_tf = (held.pose_transform(pose) for pose in (a_pose, b_pose))
            verify(np.linalg.norm(a_tf[:3, 3] - b_tf[:3, 3]) <= .0001,
                   f'Gazebo object {name} moved more than 0.1 mm')
            qa = a_pose.orientation
            qb = b_pose.orientation
            dot = abs(qa.x*qb.x + qa.y*qb.y + qa.z*qb.z + qa.w*qb.w)
            verify(2 * math.acos(min(1., dot)) <= 1e-4,
                   f'Gazebo object {name} rotated more than 0.0001 rad')
        print('DONE',yaw,round(time.monotonic()-start,1),flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':
    jobs=[mp.get_context('spawn').Process(target=worker,args=(yaw,)) for yaw in YAWS]
    for job in jobs:
        job.start()
        time.sleep(.5)
    for job in jobs: job.join()
    raise SystemExit(0 if all(job.exitcode==0 for job in jobs) else 1)
