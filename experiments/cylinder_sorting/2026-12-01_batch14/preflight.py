"""Read-only recovery preflight; never sends controller or scene commands."""
import json, math, sys
from pathlib import Path
import numpy as np
import rclpy
from gz.transport import Node as GazeboNode

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / '2026-12-01_batch13'))
import one_cycle as w

def main():
    rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    node=w.PlanNode()
    node=w.PlanNode()
    try:
        scene=node.scene(); specs=w.objects(w.load()); names={s.name for s in specs}
        observed=w.read_poses(GazeboNode(),names); world={o.id:o for o in scene.world.collision_objects}
        controls=w.controller_states(node)
        w.require(all(controls.get(n)=='active' for n in w.CONTROLLERS),'Controller inactive')
        w.require(not scene.robot_state.attached_collision_objects,'Unexpected MoveIt attachment')
        fixtures=[]
        for spec in specs:
            if spec.name==w.CYLINDER_ID: continue
            w.verify_pose(spec.name,observed[spec.name],spec.xyz,spec.yaw)
            w.verify_pose(spec.name,world[spec.name].pose,spec.xyz,spec.yaw)
            fixtures.append({'name':spec.name,'xyz_m':w.xyz(observed[spec.name]),
                             'error_mm':1000*math.dist(w.xyz(observed[spec.name]),spec.xyz)})
        preview=w.drop.Preview(node); arm,grip=w.OneCycle.joints(scene)
        frames=preview.kin.transforms(dict(zip(w.p.ARM+w.p.GRIPPER,(*arm,*grip),strict=True)))
        centers=[(frames[name]@frame)[:3,3] for name,frame,_ in preview.geometry.pads]
        previous=json.loads((HERE.parent/'2026-12-01_batch12/resumed_cycle.json').read_text())
        descent=next(s for s in previous['stages'] if s['stage']=='40 mm pickup descent')
        closure=next(s for s in previous['stages'] if s['stage']=='resumed closure verification')
        axis=np.asarray(preview.kin.fk(np.array(descent['endpoint_target_rad']),True)[4]);axis[2]=0.;axis/=np.linalg.norm(axis)
        temp=w.OneCycle.__new__(w.OneCycle);temp.preview=preview
        gap=1000*temp.gap(arm,grip,axis)
        pick_gap=1000*temp.gap(np.array(descent['endpoint_target_rad']),grip,axis)
        closed=np.asarray(closure['endpoint_target_rad'])
        reference_gap=1000*temp.gap(arm,closed,axis)
        private=w.c.scene_with(scene,omit=(w.CYLINDER_ID,))
        checker=w.drop.ContactCheck(w.p.local_scene(private,preview.model))
        checker(private.robot_state)
        report={'fixture_readback':fixtures,'arm_rad':arm.tolist(),'gripper_rad':grip.tolist(),
                'jaw_gap_mm_reconstructed_pick_axis_at_carry':gap,'jaw_gap_mm_at_recorded_pick_arm':pick_gap,
                'closed_reference_gap_mm_same_axis':reference_gap,
                'closed_joint_max_error_rad':float(max(abs(grip-closed))),
                'cylinder_xyz_m':w.xyz(observed[w.CYLINDER_ID]),
                'controller_states':controls,'private_current_state_collision_free':True,
                'private_world_cylinder_absent':all(o.id!=w.CYLINDER_ID for o in private.world.collision_objects)}
        (HERE/'preflight.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2),flush=True)
    finally:
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__': main()
