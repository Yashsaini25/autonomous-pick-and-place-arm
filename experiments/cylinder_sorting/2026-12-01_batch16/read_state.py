"""Independent, read-only Gazebo and MoveIt state snapshot."""
import json,math
from pathlib import Path
import rclpy
from gz.transport import Node as GazeboNode
import one_cycle as w

def main():
    rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    node=w.PlanNode()
    try:
        specs=w.objects(w.load());poses=w.read_poses(GazeboNode(),{s.name for s in specs})
        scene=node.scene();arm,grip=w.OneCycle.joints(scene);world={o.id:o for o in scene.world.collision_objects}
        rows=[]
        for spec in specs:
            w.verify_pose(spec.name,poses[spec.name],spec.xyz,spec.yaw)
            w.verify_pose(spec.name,world[spec.name].pose,spec.xyz,spec.yaw)
            d=math.dist(w.xyz(poses[spec.name]),w.xyz(world[spec.name].pose))
            w.require(d<=.0001,f'{spec.name} MoveIt/Gazebo mismatch')
            rows.append({'name':spec.name,'gazebo_xyz_m':w.xyz(poses[spec.name]),
                         'moveit_xyz_m':w.xyz(world[spec.name].pose),'difference_mm':d*1000,
                         'gazebo_quaternion':w.quaternion(poses[spec.name])})
        memory=next(int(line.split()[1])/1024 for line in Path('/proc/meminfo').read_text().splitlines() if line.startswith('MemAvailable:'))
        result={'arm_rad':arm.tolist(),'gripper_rad':grip.tolist(),'objects':rows,
                'controllers':w.controller_states(node),'available_memory_mib':memory,
                'attachments':[a.object.id for a in scene.robot_state.attached_collision_objects]}
        Path(__file__).with_name('state.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result,indent=2),flush=True)
    finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
