"""Resume the approved single cycle after the recorded held closure."""
from copy import deepcopy
import argparse
import json
import math
from pathlib import Path
import time
import numpy as np
import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from gz.transport import Node as GazeboNode
from rclpy.qos import qos_profile_sensor_data
import one_cycle as w

HERE=Path(__file__).resolve().parent
PREVIOUS=HERE.parent/'2026-12-01_batch10/cycle.json'
PREGRASP=HERE.parent/'2026-12-01_batch8/reconcile.json'
HELD_XYZ=(-.017278,.139305,.050006)
HELD_GRIP=np.array((-.8378123942681805,.8360175867675849,-.820072700311133,
                    .8364695839533876,.8372708274608484,-.8312715187591087))

def main(dry_run):
    previous=json.loads(PREVIOUS.read_text())
    prior_closure=next(s for s in previous['stages'] if s['stage']=='closure')
    prior_descent=next(s for s in previous['stages'] if s['stage']=='40 mm pickup descent')
    w.require(previous.get('stop_reason')=='closure finished outside its 0.002 rad endpoint tolerance.'
              and prior_closure['feedback_samples']>0 and 'switch' in prior_closure,
              'The prior closure record does not establish the expected stopped state.')
    # The old execute() reaches its post-result endpoint check only after
    # verifying SUCCEEDED and controller error code zero.
    report=deepcopy(previous)
    report['previous_stop_reason']=report.pop('stop_reason')
    report['mode']='resumed from held grasp'
    report['dry_run']=dry_run
    report['prior_controller_result']='success inferred from prior wrapper reaching post-result endpoint check'
    report['complete']=False
    out=HERE/('held_gate_guard_dry.json' if dry_run else 'resumed_cycle.json')
    if out.exists():raise FileExistsError('Refusing to overwrite prior resumed-cycle record')
    out.write_text(json.dumps(report,indent=2)+'\n')
    rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    node=w.PlanNode();gz=GazeboNode();cycle=None
    try:
        scene=node.scene(); cfg=w.load();specs=w.objects(cfg)
        names={s.name for s in specs};observed=w.read_poses(gz,names)
        world={o.id:o for o in scene.world.collision_objects}
        for s in specs:
            if s.name == w.CYLINDER_ID: continue
            w.verify_pose(s.name,observed[s.name],s.xyz,s.yaw)
            w.verify_pose(s.name,world[s.name].pose,s.xyz,s.yaw)
        cylinder=observed[w.CYLINDER_ID]
        displacement=math.dist(w.xyz(cylinder)[:2],HELD_XYZ[:2])
        w.require(displacement<=.0005,'Held cylinder moved more than 0.5 mm in XY from the closure-end pose')
        controls=w.controller_states(node)
        w.require(all(controls.get(n)=='active' for n in w.CONTROLLERS),'Controller inactive')
        w.require(not scene.robot_state.attached_collision_objects,'MoveIt already has an attached object')
        cycle=w.OneCycle.__new__(w.OneCycle)
        cycle.node=node;cycle.gz=gz;cycle.output=out;cycle.record=report
        cycle.specs=specs;cycle.pick=specs[-1]
        cycle.destination=next(s for s in specs if s.floor_z_m is not None and s.color==cycle.pick.color)
        sampler=w.SortingSampler(cfg['baskets']);first=sampler.draw();cycle.next_pick=sampler.draw()
        w.require(first.color==cycle.pick.color and first.basket is not None and cycle.next_pick.basket is not None,
                  'Seeded sample/color or bin assignment is inconsistent')
        cycle.preview=w.drop.Preview(node)
        cycle.fixture_ids=names-{w.CYLINDER_ID}
        cycle.fixtures=[o for o in scene.world.collision_objects if o.id in cycle.fixture_ids and o.id!=w.c.TABLE]
        cycle.fixed={n:observed[n] for n in cycle.fixture_ids}
        cycle.models=deepcopy(observed)
        pregrasp=json.loads(PREGRASP.read_text())['gazebo_xyz_m']
        for key,value in zip('xyz',HELD_XYZ,strict=True):setattr(cycle.models[w.CYLINDER_ID].position,key,value)
        arm,grip=cycle.joints(scene)
        w.require(max(abs(arm-np.array(prior_descent['endpoint_target_rad'])))<=.002,
                  'Arm no longer matches the recorded descent endpoint')
        w.require(max(abs(grip-np.asarray(prior_closure['endpoint_target_rad'])))<=.01,
                  'Held gripper error exceeds the 0.01 rad contact limit')
        report['held_readback']={'arm_rad':arm.tolist(),'gripper_rad':grip.tolist(),
                                 'cylinder_xyz_m':w.xyz(cylinder), 'xy_drift_from_closure_end_mm':1000*displacement,
                                 'xy_drift_from_pregrasp_mm':1000*math.dist(w.xyz(cylinder)[:2],pregrasp[:2]),
                                 'gripper_change_from_prior_readback_rad':(grip-HELD_GRIP).tolist(),
                                 'controller_states':controls,
                                 'objects':{n:w.xyz(pose) for n,pose in observed.items()}}
        cycle.save();print('Held-state readback:',json.dumps(report['held_readback']),flush=True)
        cycle.trace=w.PoseTrace(gz,cycle.fixture_ids)
        cycle.arm_hold=None;cycle.feedback_error=None;cycle.arm_latest=None;cycle.carry_watch=None
        cycle.arm_sub=node.create_subscription(JointTrajectoryControllerState,'/arm_controller/controller_state',cycle.arm_state,qos_profile_sensor_data)
        cutoff=time.monotonic()+5.
        while time.monotonic()<cutoff:
            rclpy.spin_once(node,timeout_sec=.05)
            if cycle.trace.samples and cycle.arm_latest:break
        cycle.check_pose_feed()
        sample=w.SortingSampler(cfg['baskets']).draw()
        _,_,_,_,balance=cycle.preview.pickup(sample.x,sample.y,cycle.fixtures)
        latest=w.read_poses(GazeboNode(),names)
        latest_distance=math.dist(w.xyz(latest[w.CYLINDER_ID])[:2],HELD_XYZ[:2])
        report['post_preview_readback']={'cylinder_xyz_m':w.xyz(latest[w.CYLINDER_ID]),
                                          'xy_drift_from_closure_end_mm':1000*latest_distance}
        cycle.save()
        w.require(latest_distance<=.0005,
                  'Held cylinder moved more than 0.5 mm in XY from closure end during preparation')
        for name in cycle.fixture_ids:
            w.require(math.dist(w.xyz(latest[name]),w.xyz(cycle.fixed[name]))<=.0001,
                      f'{name} moved during preparation')
            dot=abs(float(np.dot(w.quaternion(latest[name]),w.quaternion(cycle.fixed[name]))))
            w.require(2*math.acos(min(1.,dot))<=.002,f'{name} rotated during preparation')
        progress={'stage':'resumed closure verification','controller_success':True,
                  'controller_success_evidence':report['prior_controller_result'],
                  'endpoint_joint_names':w.p.GRIPPER,
                  'endpoint_target_rad':prior_closure['endpoint_target_rad']}
        report['stages'].append(progress);cycle.save()
        current=cycle.closure_endpoint(prior_closure['endpoint_target_rad'],balance['axis'],progress)
        print('Closure verification passed:',json.dumps({k:progress[k] for k in
              ('closure_gap_mm','closure_settling_time_s','closure_xy_displacement_mm','endpoint_errors_rad')}),flush=True)
        # Fresh readback immediately before planning/executing the first lift.
        # This becomes the measured rise baseline; fixed fixtures retain their
        # original 0.1 mm position and 0.002 rad orientation monitor.
        before_lift=cycle.cylinder_pose()
        before_xy=math.dist(w.xyz(before_lift)[:2],HELD_XYZ[:2])
        report['pre_lift_readback']={'xyz_m':w.xyz(before_lift),
                                     'xy_drift_from_closure_end_mm':1000*before_xy}
        cycle.save()
        w.require(before_xy<=.0005,'Held cylinder moved more than 0.5 mm in XY before the first lift')
        cycle.models[w.CYLINDER_ID]=deepcopy(before_lift)
        cycle.held_xy_guard=HELD_XYZ
        if dry_run:
            def dry_execute(stage,path,scene,collision=None,arm_cap=False,**kwargs):
                start=cycle.joints(scene)[0]
                w.require(max(abs(start-path.points[0].positions))<=.002,'Dry lift starts away from current arm')
                count=[0]
                def inspect(q):
                    count[0]+=1
                    w.require(abs(q[0])<1.5708-math.radians(1.),'Dry lift approaches joint 1 limit')
                    w.require(not arm_cap or q[1]<=math.radians(42.)+1e-7,'Dry lift exceeds pickup cap')
                    collision(w.p.state_at(scene.robot_state,q))
                w.p.replay(path,inspect,.5,1.)
                report['dry_initial_lift']={'samples':count[0],'waypoints':len(path.points)}
                return scene
            cycle.execute=dry_execute
            cycle.lift(current,cycle.cylinder_pose(),.005,8.,True)
            report['dry_validation']='PASS';cycle.save();return
        cycle.run_after_closure(current)
    except BaseException as error:
        report['stop_reason']=str(error)
        out.write_text(json.dumps(report,indent=2)+'\n')
        raise
    finally:
        if cycle is not None and hasattr(cycle,'trace'):
            cycle.trace.close()
            if hasattr(cycle,'arm_sub'):node.destroy_subscription(cycle.arm_sub)
        out.write_text(json.dumps(report,indent=2)+'\n')
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':
    parser=argparse.ArgumentParser();group=parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--dry-run',action='store_true');group.add_argument('--execute',action='store_true')
    main(parser.parse_args().dry_run)
