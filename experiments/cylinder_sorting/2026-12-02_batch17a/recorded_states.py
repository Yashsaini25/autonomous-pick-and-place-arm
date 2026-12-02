"""Replay recorded candidate states into independently captured reconstructed scenes."""
import json
from pathlib import Path
from rclpy.serialization import deserialize_message,serialize_message
from moveit_msgs.msg import PlanningScene
HERE=Path(__file__).parent;OLD=HERE.parent/'2026-12-01_batch16'
for sample,filename in [(10,'trial10_reconstructed_collision.jsonl'),(12,'trial_12.planning.jsonl'),(14,'trial_14.planning.jsonl'),(17,'trial_17.planning.jsonl'),(18,'trial_18.planning.jsonl'),(19,'trial_19.planning.jsonl')]:
 for i,line in enumerate((OLD/filename).read_text().splitlines()):
  d=json.loads(line)
  for kind in ('bins','no_bins'):
   scene=deserialize_message((HERE/f'sample_{sample:02}_{kind}.cdr').read_bytes(),PlanningScene)
   scene.robot_state.joint_state.name=d['joint_names'];scene.robot_state.joint_state.position=d['joint_positions']
   scene.robot_state.joint_state.velocity=[];scene.robot_state.joint_state.effort=[]
   (HERE/f'state_{sample:02}_{i:02}_{kind}.cdr').write_bytes(serialize_message(scene))
print('saved reconstructed private candidate states; original trajectories unavailable')
