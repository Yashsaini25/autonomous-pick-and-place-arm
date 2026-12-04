"""Hypothetical reduced-order contact; no Gazebo model or measured force."""
import csv,json
from pathlib import Path
from reduced_gripper import ReducedGripper,ScalarServo,contact_step
HERE=Path(__file__).parent;r=ReducedGripper();servo=ScalarServo(r);theta=0.;velocity=0.;rows=[]
for i in range(3000):
 x=contact_step(servo,theta,velocity,.95,.020,10000.,.001);theta=x['theta'];velocity=x['velocity']
 if i%10==0:rows.append({'time_s':i*.001,**x})
with (HERE/'contact_illustration.csv').open('w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=rows[0].keys(),lineterminator='\n');w.writeheader();w.writerows(rows)
result={'classification':'hypothetical reduced-order simulation, not measured Gazebo contact','assumed_pad_stiffness_per_finger_n_m':10000.,'assumed_inertia_kg_m2':servo.inertia,'assumed_kp':servo.kp,'assumed_kd':servo.kd,'theta_target_rad':.95,'torque_ceiling_nm':servo.limit,'final':rows[-1],'peak_servo_torque_nm':max(abs(x['servo_torque_nm']) for x in rows),'peak_modeled_normal_n':max(x['modeled_normal_n'] for x in rows)}
(HERE/'contact_illustration.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))
