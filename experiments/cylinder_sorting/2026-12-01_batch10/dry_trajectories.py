"""Plan and replay the cycle phases in a private scene, without commands."""
from copy import deepcopy
import json
import math
from pathlib import Path
import sys
import numpy as np
import rclpy

ROOT=Path(__file__).resolve().parents[3]
sys.path[:0]=[str(Path(__file__).resolve().parent), str(ROOT/'experiments/cylinder_sorting/2026-11-29_open_bins'),
              str(ROOT/'experiments/cylinder_sorting/2026-11-27_plan_only'),str(ROOT/'scripts'),str(ROOT/'experiments/yaw_sweep')]
import drop_preview as d
import bin_geometry as bins
from sorting_layout import load
from sorting_sampler import SortingSampler
from restore_cylinder_scene import objects, sdf
import one_cycle as w

OUT=Path(__file__).with_name('dry_trajectories.json')
def main():
    report={'phases':{},'commands_sent':False}
    def save(): OUT.write_text(json.dumps(report,indent=2)+'\n')
    def replay(name,path,free=False):
        if free: path=w.time_free_space(path)
        count=[0]
        def check(q):
            count[0]+=1
            if path.joint_names == d.P.ARM and abs(q[0]) >= 1.5708-math.radians(1.):
                raise RuntimeError(name+' approaches joint 1 limit')
        d.P.replay(path,check,.15 if free else .50,.60 if free else 1.)
        report['phases'][name]={'waypoints':len(path.points),'samples':count[0],
                                 'duration_s':d.P.time_seconds(path.points[-1])}
        save()
        return path
    rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    node=w.PlanNode()
    try:
        preview=d.Preview(node); cfg=load(); sample=SortingSampler(cfg['baskets']).draw()
        fixtures=tuple(bins.collision_object('dry_bin_'+key,cfg['baskets'][key]) for key in ('red','green','blue'))
        pickup=preview.pickup(sample.x,sample.y,fixtures)
        ik,start,state,pick,balance=pickup
        jaw=preview.jaw
        pre=d.P.timed_path([[jaw(1.)[n] for n in d.P.GRIPPER],
                            [jaw(1.-.025/1.14)[n] for n in d.P.GRIPPER]],d.P.GRIPPER,4.)
        replay('preclose',pre)
        replay('transit',pick['transit'],True)
        replay('descent',pick['descent'])
        replay('closure',pick['closure'])
        replay('first_lift',pick['lifts'][0]); replay('second_lift',pick['lifts'][1])
        x,y=cfg['baskets'][sample.color]
        row,route=preview.evaluate((0,0,x,y),pickup,fixtures,0.)
        if not row['full_preview'] or not route: raise RuntimeError('Private carry/open preview rejected: '+row['reason'])
        carry,end=route
        replay('carry',carry,True)
        grip=d.P.joint_values(state)
        release=d.P.timed_path([[grip[n] for n in d.P.GRIPPER],[jaw(1.)[n] for n in d.P.GRIPPER]],d.P.GRIPPER,4.)
        replay('release',release)
        # A released, upright cylinder on the bin floor and open gripper
        # represent the private scene used to plan the staged return.
        cylinder=d.c.cylinder(x,y); cylinder.pose.position.z=.036
        world=deepcopy(preview.world)
        world.world.collision_objects.extend((*fixtures,cylinder))
        world.robot_state=d.P.state_at(preview.initial,end,jaw(1.))
        origin,axis,*_=preview.kin.fk(end); knots=[end]
        for z in np.linspace(.0005,.040,80):
            target=origin+[0.,0.,z];q=preview.kin.solve(target,axis,knots[-1],100)
            if np.linalg.norm(preview.kin.fk(q)[0]-target)>.00015 or max(abs(q-knots[-1]))>.04:
                raise RuntimeError('Dry retreat vertical IK validation failed')
            knots.append(q)
        checker=d.ContactCheck(d.P.local_scene(world,preview.model))
        retreat=d.P.timed_path(knots,d.P.ARM,11.)
        d.P.replay(retreat,lambda q:checker(d.P.state_at(world.robot_state,q)),.5,1.)
        replay('retreat',retreat)
        risen=deepcopy(world);risen.robot_state=d.P.state_at(world.robot_state,knots[-1])
        node.private_world=[preview.table,*fixtures,cylinder]
        return_path,_=d.P.plan_transit(node,risen,cylinder,np.asarray(d.c.reset.INITIAL),
                                      lambda q:checker(d.P.state_at(risen.robot_state,q)))
        replay('return',return_path,True)
        next_sample=SortingSampler(cfg['baskets']);next_sample.draw();next_sample=next_sample.draw()
        reset=objects(cfg,next_sample.x,next_sample.y,next_sample.color)[-1]
        if reset.xyz[2] != .05 or not sdf(reset): raise RuntimeError('Reset schema invalid')
        reset_scene=deepcopy(world)
        reset_cylinder=next(o for o in reset_scene.world.collision_objects if o.id==d.c.CYLINDER)
        reset_cylinder.pose=d.c.pose(*reset.xyz)
        reset_scene.robot_state=d.P.state_at(world.robot_state,d.c.reset.INITIAL,jaw(1.))
        if not d.P.clear(d.P.local_scene(reset_scene,preview.model),reset_scene.robot_state):
            raise RuntimeError('The next sample at saved start is in collision')
        report['phases']['reset']={'schema':'valid','saved_start_collision_check':'pass',
                                   'target_xyz_m':reset.xyz,'color':reset.color,'service_request_sent':False}
        report['outcome']='PASS';save();print(json.dumps(report,indent=2),flush=True)
    except BaseException as error:
        report['outcome']='FAIL';report['error']=str(error);save();raise
    finally:
        node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
