"""Read and reconcile the stopped Trial 5 empty cylinder scene; no motion."""
import json,time
from pathlib import Path
import numpy as np
import rclpy
from gz.transport import Node as GazeboNode
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
import one_cycle as w
from sim_probe import gazebo_scene
from scene_reconcile import reconcile_absent

OUT=Path(__file__).with_name('trial5_reconciliation.json')

def main():
    if OUT.exists():raise RuntimeError('Refusing to overwrite existing reconciliation evidence')
    rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    node=w.PlanNode();gz=GazeboNode();events=[]
    try:
        scene=node.scene(); arm,grip=w.OneCycle.joints(scene)
        w.require(max(abs(arm-w.c.reset.INITIAL))<=.002,'Arm not at saved start')
        w.require(max(abs(grip))<=.002,'Gripper not open')
        w.require(not scene.robot_state.attached_collision_objects,'Unexpected attached object')
        controls=w.controller_states(node)
        w.require(all(controls.get(n)=='active' for n in w.CONTROLLERS),'Controller inactive')
        fixed=[s for s in w.objects(w.load()) if not s.cylinder]
        poses=w.read_poses(gz,{s.name for s in fixed});world={o.id:o for o in scene.world.collision_objects}
        for s in fixed:
            w.verify_pose(s.name,poses[s.name],s.xyz,s.yaw)
            w.verify_pose(s.name,world[s.name].pose,s.xyz,s.yaw)
        def gazebo_id():
            matches=[m.id for m in gazebo_scene(gz).model if m.name==w.CYLINDER_ID]
            w.require(len(matches)<=1,'Duplicate cylinder models')
            events.append({'event':'gazebo_readback','monotonic_s':time.monotonic(),'ids':matches})
            return matches[0] if matches else None
        def moveit_present():
            current=node.scene()
            present=any(o.id==w.CYLINDER_ID for o in current.world.collision_objects)
            events.append({'event':'moveit_readback','monotonic_s':time.monotonic(),'present':present})
            return present
        def remove():
            request=ApplyPlanningScene.Request();request.scene.is_diff=True
            request.scene.world.collision_objects=[CollisionObject(id=w.CYLINDER_ID,operation=CollisionObject.REMOVE)]
            result=node.call(ApplyPlanningScene,'/apply_planning_scene',request,timeout=8.)
            events.append({'event':'moveit_remove','success':result.success})
            return result.success
        reconcile_absent(gazebo_id,moveit_present,remove)
        result={'complete':True,'arm_saved_start_error_rad':float(max(abs(arm-w.c.reset.INITIAL))),
                'controllers':controls,'events':events,
                'outstanding_old_removal':'unknown: Trial 5 request was name-addressed and unconfirmed; no terminal acknowledgement was recorded',
                'spawn_authorized_by_this_record':False}
        OUT.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2),flush=True)
    finally:
        node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
