"""Incremental, offline kinematics and virtual-work force study."""
import csv,json,math
from pathlib import Path
import numpy as np
from reduced_gripper import ReducedGripper,JOINTS,fourbar
HERE=Path(__file__).resolve().parent
# Recorded Batch 18B retry's final selected grasp, saved in its candidate archive.
arm=[0.18951731224760526,0.6292871433993644,0.9094317046570449,0.2062892005773487,0.6152172737188908]
axis=[0.9788375190627246,0.2046389778979807,0.0]
r=ReducedGripper();open_faces=r.inner_faces(0.,arm,axis);angles=np.linspace(0,fourbar.CLOSURE_MAX,115);rows=[]
for theta in angles:
 q=r.coordinates(theta);j,dg=r.jacobian(theta,arm=arm,axis=axis)
 faces=r.inner_faces(theta,arm,axis)
 rows.append({'theta_rad':float(theta),'servo_joint_1_rad':float(q[0]),'joint_2_rad':float(q[1]),'joint_3_rad':float(q[2]),'joint_4_rad':float(q[3]),'guide_left_rad':float(q[4]),'guide_right_rad':float(q[5]),'gap_mm':1000*(faces[1]-faces[0]),'midpoint_shift_mm':500*float(sum(faces-open_faces)),'gap_derivative_mm_per_rad':1000*dg,'ideal_normal_N_per_finger_at_0_17_Nm':r.force_ideal(theta,arm=arm,axis=axis)})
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
def pad_transforms(angle):
 values=r.base | dict(zip(JOINTS,r.coordinates(angle),strict=True)) | dict(zip(r.kin.names,arm,strict=True))
 frames=r.kin.transforms(values)
 return {name:frames[name]@frame for name,frame,_ in r.pads}

open_frames=pad_transforms(0.)
contact_frames=pad_transforms(theta)
axis_vector=np.asarray(axis)/np.linalg.norm(axis)
omitted_motion={}
for name, start in open_frames.items():
 end=contact_frames[name]
 translation=end[:3,3]-start[:3,3]
 off_axis=translation-(translation@axis_vector)*axis_vector
 angle=math.acos(float(np.clip((np.trace(start[:3,:3].T@end[:3,:3])-1)/2,-1,1)))
 omitted_motion[name]={'translation_mm':(translation*1000).tolist(),
                      'off_axis_translation_mm':float(1000*np.linalg.norm(off_axis)),
                      'orientation_change_degrees':math.degrees(angle)}
face_velocity=(r.inner_faces(theta+1e-5,arm,axis)-r.inner_faces(theta-1e-5,arm,axis))/(2e-5)
result={'inputs':{'source':'Batch 18B retry selected sample-14 private candidate, not a physical measurement','arm_rad':arm,'grasp_axis_world':axis,'ideal_servo_ceiling_nm':.17},'at_20mm':{'theta_rad':theta,'joint_1_rad':-theta,'gap_mm':r.gap(theta,arm,axis)*1000,'gap_derivative_mm_per_rad':dg*1000,'ideal_normal_force_per_finger_n':r.force_ideal(theta,arm=arm,axis=axis),'mechanical_advantage_referenced_to_30mm':.03/abs(dg),'joint_jacobian':dict(zip(JOINTS,j.tolist(),strict=True)),'inner_face_derivatives_mm_per_rad':(face_velocity*1000).tolist(),'midpoint_derivative_mm_per_rad':float(sum(face_velocity)*500),'face_speed_imbalance_fraction':float(abs(abs(face_velocity[0])-abs(face_velocity[1]))/sum(abs(face_velocity)))},'linear_fit':fits,'off_axis_motion_omitted_by_parallel_rails':omitted_motion,'payload_kg':.02,'illustrative_static_force_per_finger_n':{str(mu):.02*9.81/(2*mu) for mu in (.2,.5,1.)},'limitations':['perfect unilateral symmetric static contact, no friction loss, no actuator speed/torque curve, no structural deflection or backlash','the SDF has empty ODE friction parameters and no verified effective DART friction coefficient','virtual work uses modeled gap, not measured contact force','joint_1 as the physical servo drive is an unverified assumption']}
(HERE/'geometry_metrics.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result['at_20mm'],indent=2))
