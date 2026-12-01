"""Run the approved blue-bin center drop and record its settled pose."""
import json
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT/'experiments/cylinder_sorting/2026-11-29_open_bins'),
                str(ROOT/'scripts'), str(ROOT/'experiments/yaw_sweep')]
from gz.transport import Node
from gz.msgs.pose_pb2 import Pose
from gz.msgs.boolean_pb2 import Boolean
from drop_test import PoseTrace, geometry, xyz, quaternion
from restore_cylinder_scene import available_memory, objects
from sorting_layout import load, CYLINDER_ID

OUT = Path(__file__).with_name('blue_drop.json')

def main():
    spec = next(s for s in objects(load()) if s.color == 'blue')
    target = (spec.xyz[0], spec.xyz[1], spec.floor_z_m+.025+.010)
    gz = Node()
    trace = PoseTrace(gz)
    report = {'target_xyz_m':target, 'ambiguities':[]}
    try:
        time.sleep(.5)
        trace.clear()
        available_memory()
        pose = Pose(name=CYLINDER_ID)
        pose.position.x, pose.position.y, pose.position.z = target
        pose.orientation.w = 1.
        start = time.monotonic()
        ok, reply = gz.request('/world/empty/set_pose', pose, Pose, Boolean, 5000)
        report['reply_latency_s'] = time.monotonic()-start
        report['reply_confirmed'] = bool(ok and reply.data)
        if not report['reply_confirmed']:
            report['ambiguities'].append('set_pose reply unconfirmed; judged by settled pose')
        deadline = time.monotonic()+35.
        final = None
        while time.monotonic() < deadline:
            available_memory()
            with trace.lock:
                samples = list(trace.samples)
            if samples:
                stamp, last = samples[-1]
                # Only accept a pose in the bin after the command, excluding
                # any queued poses from the previous green-bin location.
                if math.hypot(last.position.x-target[0], last.position.y-target[1]) < .04:
                    stable = [(s,p) for s,p in samples if s >= stamp-2.1]
                    if (stable and stamp-stable[0][0] >= 2.0 and
                            max(math.dist(xyz(p), xyz(last)) for _,p in stable) <= .00005):
                        final = last
                        break
            time.sleep(.05)
        if final is None:
            report['ambiguities'].append('no 2-second position stability observed')
            raise RuntimeError('Cannot establish a settled blue-bin pose.')
        gap, bottom, _ = geometry(final, spec)
        report.update(final_xyz_m=xyz(final), final_quaternion_xyzw=quaternion(final),
                      offset_xy_mm=[1000*(final.position.x-target[0]),1000*(final.position.y-target[1])],
                      inner_clearance_mm=1000*gap, floor_error_mm=1000*(bottom-spec.floor_z_m),
                      contained=bool(gap >= -.0001 and abs(bottom-spec.floor_z_m) <= .001),
                      bounce='pose trace cannot establish wall contact or bounce',
                      samples=len(samples))
        relevant = [geometry(p,spec) for _,p in samples if math.hypot(p.position.x-target[0],p.position.y-target[1])<.04]
        if relevant and min(v[0] for v in relevant if v[1] <= .04) > .001:
            report['bounce'] = 'no wall approach in sampled poses; vertical bounce not resolved'
        print(json.dumps(report, indent=2), flush=True)
        if not report['contained']:
            raise RuntimeError('Cylinder did not remain inside blue bin on its floor.')
    finally:
        OUT.write_text(json.dumps(report, indent=2)+'\n')
        trace.close()

if __name__ == '__main__':
    main()
