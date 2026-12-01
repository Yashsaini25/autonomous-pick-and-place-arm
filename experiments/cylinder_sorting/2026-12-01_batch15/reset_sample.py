"""Replace the escaped cylinder with sample 1 and independently verify it."""
import json,math,time
from pathlib import Path
import numpy as np
import rclpy
from gz.transport import Node as GazeboNode
from gz.msgs.entity_pb2 import Entity
from gz.msgs.entity_factory_pb2 import EntityFactory
from gz.msgs.boolean_pb2 import Boolean
from moveit_msgs.srv import ApplyPlanningScene
import one_cycle as w

HERE=Path(__file__).resolve().parent
def main():
    out=HERE/'reset_sample.json'
    if out.exists():raise RuntimeError('Refusing to overwrite existing reset record')
    report={'complete':False,'commands_sent':False};out.write_text(json.dumps(report)+'\n')
    rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    node=w.PlanNode();gz=GazeboNode()
    try:
        cfg=w.load();specs=w.objects(cfg);cylinder=specs[-1];names={s.name for s in specs}
        scene=node.scene();arm,grip=w.OneCycle.joints(scene)
        w.require(max(abs(arm-np.asarray(w.c.reset.INITIAL)))<=.002,'Arm is not at saved start')
        w.require(max(abs(grip))<=.002,'Gripper is not open')
        w.require(not scene.robot_state.attached_collision_objects,'Unexpected attached object')
        world={o.id:o for o in scene.world.collision_objects}
        w.require(w.CYLINDER_ID not in world,'Old shared cylinder has not been removed')
        before=w.read_poses(gz,names)
        for spec in specs[:-1]:
            w.verify_pose(spec.name,before[spec.name],spec.xyz,spec.yaw)
            w.verify_pose(spec.name,world[spec.name].pose,spec.xyz,spec.yaw)
        start=time.monotonic();a=before[w.CYLINDER_ID];time.sleep(.5)
        b=w.read_poses(GazeboNode(),{w.CYLINDER_ID})[w.CYLINDER_ID];elapsed=time.monotonic()-start
        report['escaped_before_xyz_m']=w.xyz(a);report['escaped_after_xyz_m']=w.xyz(b)
        report['escaped_speed_estimate_m_s']=math.dist(w.xyz(a),w.xyz(b))/elapsed
        report['escaped_moving']=math.dist(w.xyz(a),w.xyz(b))>.0001
        proposed=w.c.cylinder(*cylinder.xyz[:2]);private=w.c.scene_with(scene,proposed)
        w.require(w.p.clear(w.p.local_scene(private,w.drop.Preview(node).model),private.robot_state),
                  'Seeded cylinder collides with saved arm')
        report['commands_sent']=True;out.write_text(json.dumps(report,indent=2)+'\n')
        for service,message,kind in [('remove',Entity(name=w.CYLINDER_ID,type=Entity.MODEL),Entity),
            ('create',EntityFactory(name=w.CYLINDER_ID,sdf=w.sdf(cylinder),allow_renaming=False),EntityFactory)]:
            w.available_memory();ok,reply=gz.request(f'{w.WORLD}/{service}',message,kind,Boolean,5000)
            w.require(ok and reply.data,f'Gazebo did not confirm cylinder {service}')
            if service=='remove':
                limit=time.monotonic()+5
                while w.CYLINDER_ID in w.gazebo_models(gz):
                    w.require(time.monotonic()<limit,'Cylinder remained after deletion');time.sleep(.05)
        w.read_poses(gz,{w.CYLINDER_ID},settle_seconds=1.)
        report['set_pose']=w.checked_set_pose(gz,w.CYLINDER_ID,cylinder.xyz,always_poll=True)
        measured=w.read_poses(GazeboNode(),{w.CYLINDER_ID})[w.CYLINDER_ID]
        w.verify_pose(w.CYLINDER_ID,measured,cylinder.xyz,cylinder.yaw)
        obj=w.c.cylinder(*cylinder.xyz[:2]);obj.pose=w.measured_pose(measured)
        request=ApplyPlanningScene.Request();request.scene.is_diff=True
        request.scene.robot_state.is_diff=True;request.scene.world.collision_objects=[obj]
        w.require(node.call(ApplyPlanningScene,'/apply_planning_scene',request).success,'MoveIt cylinder sync failed')
        after=node.scene();synced=next(o for o in after.world.collision_objects if o.id==w.CYLINDER_ID)
        w.verify_pose(w.CYLINDER_ID,synced.pose,cylinder.xyz,cylinder.yaw)
        w.require(math.dist(w.xyz(synced.pose),w.xyz(measured))<=.0001,'MoveIt and Gazebo cylinder differ')
        actual_arm,actual_grip=w.OneCycle.joints(after)
        w.require(max(abs(actual_arm-arm))<=.0001 and max(abs(actual_grip-grip))<=.001,'Arm or gripper changed during reset')
        report.update(complete=True,color=cylinder.color,gazebo_xyz_m=w.xyz(measured),moveit_xyz_m=w.xyz(synced.pose),
                      arm_error_rad=float(max(abs(actual_arm-np.asarray(w.c.reset.INITIAL)))))
        out.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2),flush=True)
    except BaseException as error:
        report['error']=str(error);out.write_text(json.dumps(report,indent=2)+'\n');raise
    finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
