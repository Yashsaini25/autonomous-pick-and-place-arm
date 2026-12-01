"""Dry-plan or execute the approved open-gripper staged recovery."""
import argparse
from copy import deepcopy
import json
import math
from pathlib import Path
import time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from control_msgs.msg import JointTrajectoryControllerState
from gz.transport import Node as GazeboNode
import one_cycle as w

HERE=Path(__file__).resolve().parent
d,p,c=w.drop,w.p,w.c

def main(execute):
    rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    node=w.PlanNode();gz=GazeboNode();cycle=None
    report={'mode':'execute' if execute else 'dry-run','stages':[],'commands_sent':False}
    output=HERE/('recovery.json' if execute else 'recovery_dry.json')
    try:
        cycle=w.OneCycle.__new__(w.OneCycle)
        cycle.node=node;cycle.gz=gz;cycle.output=output;cycle.record=report
        cycle.preview=d.Preview(node)
        scene=node.scene();cycle.specs=w.objects(w.load())
        names={s.name for s in cycle.specs};cycle.models=w.read_poses(gz,names)
        world={o.id:o for o in scene.world.collision_objects}
        for spec in cycle.specs:
            w.verify_pose(spec.name,cycle.models[spec.name],spec.xyz,spec.yaw)
            w.verify_pose(spec.name,world[spec.name].pose,spec.xyz,spec.yaw)
        controls=w.controller_states(node)
        w.require(all(controls.get(n)=='active' for n in w.CONTROLLERS),'Controller inactive')
        w.require(not scene.robot_state.attached_collision_objects,'Unexpected attached object')
        arm,grip=cycle.joints(scene)
        reference=np.asarray(json.loads((HERE.parent/'2026-12-01_batch9/reconstructed_preview.json').read_text())['reconstructed_target_rad'])
        w.require(max(abs(arm-reference))<=.002,'Arm differs from approved reconstructed pregrasp by more than 0.002 rad')
        cycle.fixture_ids=names-{w.CYLINDER_ID};cycle.fixed={n:cycle.models[n] for n in cycle.fixture_ids}
        cycle.trace=w.PoseTrace(gz,cycle.fixture_ids);cycle.arm_hold=None;cycle.feedback_error=None;cycle.arm_latest=None
        cycle.arm_sub=node.create_subscription(JointTrajectoryControllerState,'/arm_controller/controller_state',cycle.arm_state,qos_profile_sensor_data)
        deadline=time.monotonic()+5.
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            try: cycle.check_pose_feed(seated=True);break
            except RuntimeError: pass
        cycle.check_pose_feed(seated=True)
        opening=cycle.grip_path(scene,1.)
        check=d.ContactCheck(p.local_scene(scene,cycle.preview.model))
        p.replay(opening,lambda q:check(p.state_at(scene.robot_state,arm,dict(zip(p.GRIPPER,q,strict=True)))),.5,1.)
        opened=deepcopy(scene);opened.robot_state=p.state_at(scene.robot_state,arm,cycle.preview.jaw(1.))
        checker=d.ContactCheck(p.local_scene(opened,cycle.preview.model));kin=cycle.preview.kin
        origin,axis,*_=kin.fk(arm);knots=[arm]
        for z in np.linspace(.0005,.040,80):
            target=origin+[0.,0.,z];q=kin.solve(target,axis,knots[-1],100)
            w.require(np.linalg.norm(kin.fk(q)[0]-target)<=.00015 and max(abs(q-knots[-1]))<=.04,'Recovery vertical IK failed')
            w.require(abs(q[0])<1.5708-math.radians(1.),'Recovery approaches joint 1 limit')
            knots.append(q)
        retreat=p.timed_path(knots,p.ARM,11.)
        p.replay(retreat,lambda q:checker(p.state_at(opened.robot_state,q)),.5,1.)
        risen=deepcopy(opened);risen.robot_state=p.state_at(opened.robot_state,knots[-1])
        cylinder=next(o for o in risen.world.collision_objects if o.id==w.CYLINDER_ID)
        home,_=p.plan_transit(node,risen,cylinder,np.asarray(c.reset.INITIAL),lambda q:checker(p.state_at(risen.robot_state,q)))
        home=w.time_free_space(home)
        p.replay(home,lambda q:checker(p.state_at(risen.robot_state,q)),.15,.60)
        report.update(dry_validation='PASS',start_rad=arm.tolist(),reference_error_rad=float(max(abs(arm-reference))),
                      retreat_rise_mm=float(1000*(kin.fk(knots[-1])[0][2]-origin[2])),
                      opening_waypoints=len(opening.points),retreat_waypoints=len(retreat.points),return_waypoints=len(home.points))
        cycle.save();print(json.dumps(report,indent=2),flush=True)
        if not execute:return
        report['commands_sent']=True;cycle.save()
        current=cycle.execute('recovery open',opening,scene,collision=check,seated=True)
        current=cycle.execute('recovery 40 mm retreat',retreat,current,seated=True)
        current=cycle.execute('recovery OMPL return',home,current,seated=True,free=True)
        final=cycle.joints(current)[0];error=float(max(abs(final-np.asarray(c.reset.INITIAL))))
        report['saved_start_error_rad']=error
        w.require(error<=.002,'Recovery ended outside the saved-start tolerance')
        report['complete']=True;cycle.save();print('Recovery saved-start error',error,flush=True)
    except BaseException as error:
        report['stop_reason']=str(error)
        output.write_text(json.dumps(report,indent=2)+'\n')
        raise
    finally:
        if cycle is not None and hasattr(cycle,'trace'):
            cycle.trace.close()
            if hasattr(cycle,'arm_sub'):node.destroy_subscription(cycle.arm_sub)
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':
    parser=argparse.ArgumentParser();group=parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--dry-run',action='store_true');group.add_argument('--execute',action='store_true')
    main(parser.parse_args().execute)
