"""Checked opening and staged return with the physical cylinder modeled."""
import argparse,json,math,time
from copy import deepcopy
from pathlib import Path
import numpy as np
import rclpy
from gz.transport import Node as GazeboNode
import one_cycle as w

HERE=Path(__file__).resolve().parent
def main(execute):
    out=HERE/('recovery.json' if execute else 'recovery_dry.json')
    if out.exists():raise RuntimeError('Refusing to overwrite recovery record')
    report={'mode':'execute' if execute else 'dry','stages':[],'tracking_trips':[],
            'commands_sent':False,'complete':False};out.write_text(json.dumps(report)+'\n')
    rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    node=w.PlanNode();gz=GazeboNode();cycle=None
    try:
        scene=node.scene();specs=w.objects(w.load());names={s.name for s in specs}
        poses=w.read_poses(gz,names);world={o.id:o for o in scene.world.collision_objects}
        w.require(all(w.controller_states(node).get(n)=='active' for n in w.CONTROLLERS),'Controller inactive')
        w.require(not scene.robot_state.attached_collision_objects,'Unexpected attachment')
        for spec in specs:
            w.verify_pose(spec.name,poses[spec.name],spec.xyz,spec.yaw)
            w.verify_pose(spec.name,world[spec.name].pose,spec.xyz,spec.yaw)
            w.require(math.dist(w.xyz(poses[spec.name]),w.xyz(world[spec.name].pose))<=.0001,
                      f'{spec.name} scene mismatch')
        arm,grip=w.OneCycle.joints(scene)
        cycle=w.OneCycle.__new__(w.OneCycle);cycle.node=node;cycle.gz=gz;cycle.output=out;cycle.record=report
        cycle.preview=w.drop.Preview(node);cycle.specs=specs;cycle.models=poses
        cycle.fixture_ids=names-{w.CYLINDER_ID};cycle.fixed={n:poses[n] for n in cycle.fixture_ids}
        cycle.trace=w.PoseTrace(gz,cycle.fixture_ids);cycle.arm_hold=None;cycle.feedback_error=None
        cycle.arm_latest=None;cycle.carry_watch=None;cycle.held_xy_guard=None;cycle.held_gripper_target=None
        cycle.executing=False;cycle.phase='recovery preflight'
        cycle.feedback=w.FeedbackMonitor(cycle.arm_state,lambda:cycle.phase,HERE/'stale_feedback.jsonl')
        cycle.feedback.wait_initial();deadline=time.monotonic()+5.
        while not cycle.trace.samples and time.monotonic()<deadline:time.sleep(.05)
        cycle.check_pose_feed()
        report['initial_arm_rad']=arm.tolist();report['initial_gripper_rad']=grip.tolist()
        report['cylinder_xyz_m']=w.xyz(poses[w.CYLINDER_ID])
        report['scene_cylinder_present_during_validation']=w.CYLINDER_ID in world
        opening=cycle.grip_path(scene,1.)
        contact=w.drop.ContactCheck(w.p.local_scene(scene,cycle.preview.model))
        for finger in ('finger_1','finger_2'):contact.local.allowed_collision_matrix.set_entry(finger,w.CYLINDER_ID,True)
        w.p.replay(opening,lambda q:contact(w.p.state_at(scene.robot_state,arm,dict(zip(w.p.GRIPPER,q,strict=True)))),.5,1.)
        opened=deepcopy(scene);opened.robot_state=w.p.state_at(scene.robot_state,arm,cycle.preview.jaw(1.))
        checker=w.drop.ContactCheck(w.p.local_scene(opened,cycle.preview.model));kin=cycle.preview.kin
        origin,axis,*_=kin.fk(arm);knots=[arm]
        for z in np.linspace(.0005,.040,80):
            target=origin+[0.,0.,z];q=kin.solve(target,axis,knots[-1],100)
            w.require(np.linalg.norm(kin.fk(q)[0]-target)<=.00015 and max(abs(q-knots[-1]))<=.04,'Retreat IK failed')
            w.require(abs(q[0])<1.5708-math.radians(1.),'Retreat approaches joint 1 limit');knots.append(q)
        retreat=w.p.timed_path(knots,w.p.ARM,11.)
        w.p.replay(retreat,lambda q:checker(w.p.state_at(opened.robot_state,q)),.5,1.)
        risen=deepcopy(opened);risen.robot_state=w.p.state_at(opened.robot_state,knots[-1])
        cylinder=next(o for o in risen.world.collision_objects if o.id==w.CYLINDER_ID)
        home,_=w.p.plan_transit(node,risen,cylinder,np.asarray(w.c.reset.INITIAL),
                                lambda q:checker(w.p.state_at(risen.robot_state,q)))
        w.p.replay(w.time_free_space(home),lambda q:checker(w.p.state_at(risen.robot_state,q)),.15,.60)
        report.update(opening_validated=True,retreat_validated=True,return_validated=True,
                      retreat_waypoints=len(retreat.points),return_waypoints=len(home.points))
        cycle.save();print('Opening, 40 mm retreat and OMPL return validated with cylinder present.',flush=True)
        if not execute:report['complete']=True;cycle.save();return
        report['commands_sent']=True;cycle.save()
        current=cycle.execute('recovery open',opening,scene,collision=contact)
        current=cycle.execute('recovery 40 mm retreat',retreat,current)
        current=cycle.execute('recovery OMPL return',home,current,free=True)
        error=float(max(abs(cycle.joints(current)[0]-np.asarray(w.c.reset.INITIAL))))
        report['saved_start_error_rad']=error
        w.require(error<=.002,'Recovery failed saved-start tolerance')
        report['complete']=True;cycle.save();print('Recovery complete',error,flush=True)
    except BaseException as error:
        report['stop_reason']=str(error);out.write_text(json.dumps(report,indent=2)+'\n');raise
    finally:
        if cycle is not None and hasattr(cycle,'feedback'):cycle.feedback.close()
        if cycle is not None and hasattr(cycle,'trace'):cycle.trace.close()
        node.destroy_node();rclpy.shutdown()
if __name__=='__main__':
    ap=argparse.ArgumentParser();group=ap.add_mutually_exclusive_group(required=True)
    group.add_argument('--dry-run',action='store_true');group.add_argument('--execute',action='store_true')
    main(ap.parse_args().execute)
