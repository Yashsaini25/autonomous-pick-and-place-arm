#!/usr/bin/env python3
"""Geometry-based kinematics of the SolidWorks gear + dual four-bar gripper.

All coordinates and lengths are in millimetres in the STEP assembly XY plane.
One 'closure' parameter controls the two meshing 1:1 gears.  The remaining
four revolute joint angles are solved from the linkage circle intersections.

This module has no ROS dependencies and can be tested with plain python3.
"""
import math

CLOSURE_MAX = 1.14  # radians, conservatively before finger-to-finger contact
# SolidWorks STEP circle-hole centres (mm), assembly at its supplied open pose:
# G: gear fixed pivot; P: gear-to-finger pivot;
# H: stationary guide pivot; Q: guide-to-finger pivot.
PIVOTS = {
    'right': dict(G=(-81.98, 22.61), P=(-52.38, 14.28),
                  H=(-90.88, 2.61), Q=(-61.08, -5.93), sign=-1),
    'left':  dict(G=(-108.88, 22.61), P=(-137.03, 10.23),
                  H=(-100.88, 2.61), Q=(-129.07, -10.28), sign=+1),
}

def add(a, b): return (a[0]+b[0],a[1]+b[1])
def sub(a, b): return (a[0]-b[0],a[1]-b[1])
def mul(a, k): return (a[0]*k,a[1]*k)
def norm(v): return math.hypot(*v)
def angle(v): return math.atan2(v[1],v[0])
def cross(a,b): return a[0]*b[1]-a[1]*b[0]
def rotate(v, t):
    c,s=math.cos(t),math.sin(t)
    return (c*v[0]-s*v[1],s*v[0]+c*v[1])

def one_side(side, closure):
    """Return (gear, finger_relative_to_gear, guide, P_xy, Q_xy).

    The assembly's open pose is the zero position for every new gripper joint.
    The solution branch is selected by the original SolidWorks configuration,
    not by nearest-to-initial (which can incorrectly flip during closing).
    """
    g=PIVOTS[side]
    G,P0,H,Q0=(g[n] for n in ('G','P','H','Q'))
    gear_angle=g['sign'] * closure
    P=add(G,rotate(sub(P0,G),gear_angle))
    r_guide=norm(sub(Q0,H));r_finger=norm(sub(Q0,P0))
    delta=sub(P,H);d=norm(delta)
    if d<1e-8:raise ValueError('Degenerate four-bar geometry: coincident circle centres')
    a=(r_guide*r_guide -r_finger*r_finger +d*d)/(2*d)
    h2=r_guide*r_guide-a*a
    if h2 < -1e-7:raise ValueError('Outside feasible four-bar linkage range')
    h=math.sqrt(max(0.,h2));u=mul(delta,1/d)
    perp=(-u[1],u[0])
    sign=1 if cross(sub(P0,H),sub(Q0,H))>0 else -1
    Q=add(add(H,mul(u,a)),mul(perp,sign*h))
    finger_absolute=angle(sub(Q,P))-angle(sub(Q0,P0))
    guide_absolute=angle(sub(Q,H))-angle(sub(Q0,H))
    return (gear_angle,finger_absolute-gear_angle,guide_absolute,P,Q)

def joint_positions(open_fraction):
    """From 0=closed, 1=open, return six commanded revolute joint positions (rad)."""
    if not isinstance(open_fraction,(float,int)) or not math.isfinite(open_fraction):
        raise ValueError('open_fraction must be finite')
    openness=max(0.,min(1.,float(open_fraction)))
    closure=CLOSURE_MAX*(1.0-openness)
    r=one_side('right',closure)
    l=one_side('left',closure)
    return {
        'gripper_joint_1':r[0], 'gripper_joint_2':l[0],
        'gripper_joint_4':r[1], 'gripper_joint_3':l[1],
        'gripper_guide_right_joint':r[2],
        'gripper_guide_left_joint':l[2],
    }

if __name__=='__main__':
    for v in (1.0,0.5,0.0):
        print('open fraction',v,'joint positions [rad]',joint_positions(v))
