"""Spawn the next unattempted sample after an independently verified boundary."""
import json,time
from copy import deepcopy
from pathlib import Path
import rclpy
from gz.transport import Node
import one_cycle as w
from instance_reset import InstanceReset
from instance_backend import Backend
from identities import IdentityLedger
from batch_runner import atomic

HERE=Path(__file__).parent

def main():
 progress_path=HERE/'progress.json';state=json.loads(progress_path.read_text())
 w.require(state['next_sample']==6 and state.get('in_progress') is None and state.get('automatic_recoveries')==0,'Unexpected progress')
 w.require(not state.get('current_identity'),'Instance already assigned; do not repeat')
 checks=(HERE/'boundary_checks.jsonl').read_text().splitlines()
 w.require(len(checks)>=2 and all(json.loads(x)['safe'] for x in checks[-2:]),'Two boundary checks required')
 rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
 node=w.PlanNode();gz=Node();events=[]
 try:
  scene=node.scene();arm,grip=w.OneCycle.joints(scene)
  w.require(max(abs(arm-w.c.reset.INITIAL))<=.002 and max(abs(grip))<=.002,'Arm not at home and open')
  w.require(not scene.robot_state.attached_collision_objects,'Unexpected attachment')
  states=w.controller_states(node);w.require(all(states.get(n)=='active' for n in w.CONTROLLERS),'Controller inactive')
  sampler=w.SortingSampler(w.load()['baskets'])
  for _ in range(6):pick=sampler.draw()
  spec=w.objects(w.load(),pick.x,pick.y,pick.color)[-1]
  proposed=deepcopy(scene)
  proposed.world.collision_objects.append(w.c.cylinder(pick.x,pick.y))
  model,_=w.c.held.load_models(node.call,proposed.robot_state)
  w.require(w.p.clear(w.p.local_scene(proposed,model),proposed.robot_state),
            'Sample 6 cylinder would collide with the current robot state')
  ledger=IdentityLedger(HERE/'identities.json');manager=InstanceReset(Backend(node,gz),ledger,events.append)
  identity=manager.spawn(spec,6)
  state.update(current_identity=identity,stopped=None)
  atomic(progress_path,state)
  atomic(HERE/'sample6_prepared.json',{'identity':identity,'color':pick.color,'xyz_m':list(spec.xyz),'events':events})
  print(json.dumps({'identity':identity,'color':pick.color,'xyz_m':list(spec.xyz)},indent=2),flush=True)
 finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
