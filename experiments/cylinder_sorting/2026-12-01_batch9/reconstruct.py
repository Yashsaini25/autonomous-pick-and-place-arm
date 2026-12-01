"""Reconstruct a private pickup preview; this is not the saved executed goal."""
import json
import math
from pathlib import Path
import sys
import numpy as np
ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT/'experiments/cylinder_sorting/2026-11-29_open_bins'),
                str(ROOT/'experiments/cylinder_sorting/2026-11-27_plan_only'), str(ROOT/'scripts')]
import rclpy
import drop_preview as drop
from sorting_layout import load
from sorting_sampler import SortingSampler

def main():
    rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    node=drop.c.PlanNode()
    try:
        preview=drop.Preview(node)
        scene=node.scene()
        fixtures=[o for o in scene.world.collision_objects if o.id.startswith('sorting_bin_')]
        sample=SortingSampler(load()['baskets']).draw()
        _,_,_,result,_=preview.pickup(sample.x,sample.y,fixtures)
        target=np.array(result['transit'].points[-1].positions)
        actual=np.array([drop.P.joint_values(scene.robot_state)[n] for n in drop.P.ARM])
        position=preview.kin.fk(actual)[0]; target_position=preview.kin.fk(target)[0]
        report={'note':'New reconstructed preview, not proven identical to the executed goal.',
                'reconstructed_target_rad':target.tolist(), 'measured_rad':actual.tolist(),
                'errors_rad':(actual-target).tolist(), 'max_error_rad':float(max(abs(actual-target))),
                'tool_position_error_mm':float(1000*np.linalg.norm(position-target_position)),
                'minimum_transit_descent_clearance_mm':result['minimum_transit_descent_clearance_mm']}
        Path(__file__).with_name('reconstructed_preview.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2),flush=True)
    finally:
        node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
