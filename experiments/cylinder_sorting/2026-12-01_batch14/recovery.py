"""Recovery after the cylinder escaped: open, then checked OMPL return."""
import argparse, json, math, sys, time
from copy import deepcopy
from pathlib import Path
import numpy as np
import rclpy
from gz.transport import Node as GazeboNode
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'2026-12-01_batch13'))
import one_cycle as w

def main(execute):
    out=HERE/('recovery.json' if execute else 'recovery_dry.json')
    if out.exists():raise RuntimeError('Refusing to overwrite recovery record')
    report={'mode':'execute' if execute else 'dry','stages':[],'tracking_trips':[],
            'commands_sent':False,'complete':False}
    out.write_text(json.dumps(report)+'\n')
    rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    node=w.PlanNode();gz=GazeboNode();cycle=None
    try:
        scene=node.scene();specs=w.objects(w.load());names={s.name for s in specs}
        observed=w.read_poses(gz,names);world={o.id:o for o in scene.world.collision_objects}
        controls=w.controller_states(node)
        w.require(all(controls.get(n)=='active' for n in w.CONTROLLERS),'Inactive controller')
        w.require(not scene.robot_state.attached_collision_objects,'Unexpected attached object')
        for spec in specs:
            if spec.name==w.CYLINDER_ID: continue
            w.verify_pose(spec.name,observed[spec.name],spec.xyz,spec.yaw)
            w.verify_pose(spec.name,world[spec.name].pose,spec.xyz,spec.yaw)
        arm,grip=w.OneCycle.joints(scene)
        previous=json.loads((HERE.parent/'2026-12-01_batch12/resumed_cycle.json').read_text())
        target=next(s for s in previous['stages'] if s['stage']=='resumed closure verification')['endpoint_target_rad']
        w.require(max(abs(grip-np.asarray(target)))<.002,'Gripper differs from empty closure target')
        w.require(math.dist(w.xyz(observed[w.CYLINDER_ID])[:2],(0.,0.))>1.,'Cylinder is not far from arm')
        cycle=w.OneCycle.__new__(w.OneCycle);cycle.node=node;cycle.gz=gz;cycle.output=out;cycle.record=report
        cycle.preview=w.drop.Preview(node);cycle.specs=specs;cycle.models=observed
        cycle.fixture_ids=names-{w.CYLINDER_ID};cycle.fixed={n:observed[n] for n in cycle.fixture_ids}
        cycle.trace=w.PoseTrace(gz,cycle.fixture_ids);cycle.arm_hold=None;cycle.feedback_error=None
        cycle.arm_latest=None;cycle.carry_watch=None;cycle.held_xy_guard=None;cycle.executing=False
        cycle.phase='recovery preflight';cycle.feedback=w.FeedbackMonitor(cycle.arm_state,lambda:cycle.phase,HERE/'stale_feedback.jsonl')
        cycle.feedback.wait_initial()
        deadline=time.monotonic()+5
        while not cycle.trace.samples and time.monotonic()<deadline:time.sleep(.05)
        cycle.check_pose_feed()
        private=w.c.scene_with(scene,omit=(w.CYLINDER_ID,))
        opening=cycle.grip_path(private,1.)
        check=w.drop.ContactCheck(w.p.local_scene(private,cycle.preview.model))
        w.p.replay(opening,lambda q:check(w.p.state_at(private.robot_state,arm,dict(zip(w.p.GRIPPER,q,strict=True)))),.5,1.)
        report['opening_validated']=True;cycle.save()
        if execute:
            print('Opening validated; commanding gripper open.',flush=True)
            report['commands_sent']=True;cycle.save()
            cycle.execute('recovery open',opening,private,collision=check)
            scene=node.scene()
            req=ApplyPlanningScene.Request();req.scene=PlanningScene();req.scene.is_diff=True
            req.scene.world.collision_objects=[CollisionObject(id=w.CYLINDER_ID,operation=CollisionObject.REMOVE)]
            w.require(node.call(ApplyPlanningScene,'/apply_planning_scene',req).success,'MoveIt cylinder removal failed')
            scene=node.scene()
            w.require(all(o.id!=w.CYLINDER_ID for o in scene.world.collision_objects),'MoveIt cylinder still present')
            report['shared_cylinder_removed']=True
        else:
            scene=deepcopy(private);scene.robot_state=w.p.state_at(scene.robot_state,arm,cycle.preview.jaw(1.))
            node.private_world=[CollisionObject(id=w.CYLINDER_ID,operation=CollisionObject.REMOVE)]
        arm,_=cycle.joints(scene)
        checker=w.drop.ContactCheck(w.p.local_scene(scene,cycle.preview.model))
        table=next(o for o in scene.world.collision_objects if o.id==w.c.TABLE)
        cycle.phase='planning recovery OMPL return'
        path,count=w.p.plan_transit(node,scene,table,np.asarray(w.c.reset.INITIAL),
                                   lambda q:checker(w.p.state_at(scene.robot_state,q)))
        checked=w.time_free_space(path)
        w.p.replay(checked,lambda q:checker(w.p.state_at(scene.robot_state,q)),.15,.60)
        report.update(return_validated=True,return_waypoints=len(path.points),validation_samples=count)
        cycle.save();print('Recovery return path validated:',len(path.points),'waypoints',flush=True)
        if not execute:
            report['complete']=True;cycle.save();return
        current=cycle.execute('recovery OMPL return',path,scene,free=True)
        error=float(max(abs(cycle.joints(current)[0]-np.asarray(w.c.reset.INITIAL))))
        report['saved_start_error_rad']=error;cycle.save()
        w.require(error<=.002,'Saved-start error exceeds 0.002 rad')
        report['complete']=True;cycle.save();print('Recovery complete; saved-start error',error,flush=True)
    except BaseException as error:
        report['stop_reason']=str(error);out.write_text(json.dumps(report,indent=2)+'\n');raise
    finally:
        if cycle is not None and hasattr(cycle,'feedback'):cycle.feedback.close()
        if cycle is not None and hasattr(cycle,'trace'):cycle.trace.close()
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':
    ap=argparse.ArgumentParser();g=ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--dry-run',action='store_true');g.add_argument('--execute',action='store_true')
    main(ap.parse_args().execute)
