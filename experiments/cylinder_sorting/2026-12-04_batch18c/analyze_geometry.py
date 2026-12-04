"""Incremental, offline kinematics and virtual-work force study."""
import csv,json,math
from pathlib import Path
import numpy as np
from reduced_gripper import ReducedGripper,JOINTS,fourbar
HERE=Path(__file__).resolve().parent
# Recorded Batch 18B retry's final selected grasp, saved in its candidate archive.
arm=[0.18951731224760526,0.6292871433993644,0.9094317046570449,0.2062892005773487,0.6152172737188908]
axis=[0.9788375190627246,0.2046389778979807,0.0]
r=ReducedGripper();angles=np.linspace(0,fourbar.CLOSURE_MAX,115);rows=[]
for theta in angles:
 q=r.coordinates(theta);j,dg=r.jacobian(theta,arm=arm,axis=axis)
 rows.append({'theta_rad':float(theta),'servo_joint_1_rad':float(q[0]),'joint_2_rad':float(q[1]),'joint_3_rad':float(q[2]),'joint_4_rad':float(q[3]),'guide_left_rad':float(q[4]),'guide_right_rad':float(q[5]),'gap_mm':1000*r.gap(theta,arm,axis),'gap_derivative_mm_per_rad':1000*dg,'ideal_normal_N_per_finger_at_0_17_Nm':r.force_ideal(theta,arm=arm,axis=axis)})
with (HERE/'geometry.csv').open('w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n');w.writeheader();w.writerows(rows)
lo,hi=0.,fourbar.CLOSURE_MAX
for _ in range(60):
 mid=(lo+hi)/2
 if r.gap(mid,arm,axis)>.020:lo=mid
 else:hi=mid
theta=(lo+hi)/2;j,dg=r.jacobian(theta,arm=arm,axis=axis);samples=np.array([r.coordinates(x) for x in angles]);fits={}
for i,name in enumerate(JOINTS):
 co=np.polyfit(angles,samples[:,i],1);fits[name]={'slope_per_closure':float(co[0]),'max_linear_residual_rad':float(max(abs(samples[:,i]-np.polyval(co,angles))))}
face_velocity=(r.inner_faces(theta+1e-5,arm,axis)-r.inner_faces(theta-1e-5,arm,axis))/(2e-5)
result={'inputs':{'source':'Batch 18B retry selected sample-14 private candidate, not a physical measurement','arm_rad':arm,'grasp_axis_world':axis,'ideal_servo_ceiling_nm':.17},'at_20mm':{'theta_rad':theta,'joint_1_rad':-theta,'gap_mm':r.gap(theta,arm,axis)*1000,'gap_derivative_mm_per_rad':dg*1000,'ideal_normal_force_per_finger_n':r.force_ideal(theta,arm=arm,axis=axis),'mechanical_advantage_referenced_to_30mm':.03/abs(dg),'joint_jacobian':dict(zip(JOINTS,j.tolist(),strict=True)),'inner_face_derivatives_mm_per_rad':(face_velocity*1000).tolist(),'midpoint_derivative_mm_per_rad':float(sum(face_velocity)*500),'face_speed_imbalance_fraction':float(abs(abs(face_velocity[0])-abs(face_velocity[1]))/sum(abs(face_velocity)))},'linear_fit':fits,'payload_kg':.02,'illustrative_static_force_per_finger_n':{str(mu):.02*9.81/(2*mu) for mu in (.2,.5,1.)},'limitations':['perfect unilateral symmetric static contact, no friction loss, no actuator speed/torque curve, no structural deflection or backlash','the SDF has empty ODE friction parameters and no verified effective DART friction coefficient','virtual work uses modeled gap, not measured contact force','joint_1 as the physical servo drive is an unverified assumption']}
(HERE/'geometry_metrics.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result['at_20mm'],indent=2))
