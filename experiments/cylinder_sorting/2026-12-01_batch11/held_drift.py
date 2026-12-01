"""Observe the held cylinder for ten seconds without issuing commands."""
import csv
import json
import math
from pathlib import Path
import sys
import time
ROOT=Path(__file__).resolve().parents[3]
sys.path[:0]=[str(ROOT/'experiments/cylinder_sorting/2026-11-29_open_bins'),
              str(ROOT/'scripts'),str(ROOT/'experiments/yaw_sweep')]
from gz.transport import Node
from drop_test import PoseTrace, xyz

HERE=Path(__file__).resolve().parent
def main():
    trace=PoseTrace(Node());rows=[]
    try:
        deadline=time.monotonic()+5.
        while time.monotonic()<deadline:
            with trace.lock:
                if trace.samples:break
            time.sleep(.02)
        else:raise RuntimeError('No Gazebo cylinder pose feedback')
        start=time.monotonic()
        for i in range(101):
            delay=start+i*.1-time.monotonic()
            if delay>0:time.sleep(delay)
            with trace.lock:
                stamp,pose=trace.samples[-1];age=time.monotonic()-trace.latest_wall
            rows.append((time.monotonic()-start,stamp,age,*xyz(pose)))
        with (HERE/'held_drift.csv').open('w',newline='') as f:
            writer=csv.writer(f,lineterminator='\n');writer.writerow(['elapsed_s','sim_stamp_s','age_s','x_m','y_m','z_m']);writer.writerows(rows)
        baseline=(-.017278,.139305,.050006)
        first=rows[0][3:];last=rows[-1][3:]
        report={'samples':len(rows),'first_xyz_m':first,'last_xyz_m':last,
                'first_to_last_mm':1000*math.dist(first,last),
                'max_from_first_mm':1000*max(math.dist(first,r[3:]) for r in rows),
                'last_from_supplied_mm':1000*math.dist(baseline,last),
                'max_feedback_age_s':max(r[2] for r in rows)}
        (HERE/'held_drift.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2))
    finally:trace.close()
if __name__=='__main__':main()
