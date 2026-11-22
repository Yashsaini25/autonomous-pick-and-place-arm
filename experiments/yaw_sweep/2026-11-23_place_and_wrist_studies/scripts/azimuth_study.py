"""Fit available open-approach jaw bands and refine cube yaws on the 155 mm ring."""
import csv
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(1, str(HERE.parent))

import workspace_preview as w
COLUMNS = ('position x_m y_m cube_yaw_deg tilt_deg ik_yaw_samples approach_ik_paths_considered '
           'open_approach_yaw_samples jaw_min_deg jaw_max_deg passing_grasp passing_jaw_deg '
           'approach_azimuth_deg pad1_deg pad2_deg edge1_mm edge2_mm support_buffer_mm').split()


class Ring(w.Study):
    def reach(self, center):
        azimuth=math.degrees(math.atan2(center[1],center[0]))
        found={}
        for n in range(-12,13):
            a=azimuth-65+n*.5
            axis=w.np.array([math.cos(math.radians(a)),math.sin(math.radians(a)),0.])
            seed=next(reversed(found.values()))[1] if found else self.seed
            q=self.kin.solve(center,None,seed,65,closing_axis=axis)
            xyz,_,_,_,actual,_=self.kin.fk(q,True)
            if w.np.linalg.norm(xyz-center)<=.00015 and actual@axis>=math.cos(math.radians(1)):
                found[a]=(axis,q)
        return found


def main():
    node=w.p.ResetPickStart('azimuth_ring_preview')
    try:
        study=Ring(node)
        with (HERE/'azimuth_ring.csv').open('x',newline='') as f:
            writer=csv.writer(f,lineterminator='\n');writer.writerow(COLUMNS)
            for az in range(40,91,5):
                a=math.radians(az)
                # The baseline study found the working band near azimuth-65.
                # Test integer cube yaws across that band, wrapped by square symmetry.
                w.YAWS=tuple(sorted({(i+45)%90-45 for i in range(az-69,az-60)}))
                study.study(f'az{az}',.155*math.cos(a),.155*math.sin(a),(0,),writer,f)
    finally:
        node.destroy_node()


if __name__=='__main__':
    w.rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    try:main()
    finally:w.rclpy.shutdown()
