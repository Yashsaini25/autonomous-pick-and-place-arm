"""Read-only independent Gazebo state and MoveIt/RSP mass verification."""
import argparse,json,math,subprocess,sys,tempfile
from pathlib import Path
from xml.etree import ElementTree as ET
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).parent;sys.path.insert(0,str(ROOT/'src/robot_arm_control'))
import rclpy
from rclpy.node import Node as ROSNode
from rcl_interfaces.srv import GetParameters
from gz.transport import Node as GazeboNode
from gz.msgs.empty_pb2 import Empty
from gz.msgs.scene_pb2 import Scene
from gz.msgs.serialized_map_pb2 import SerializedStepMap
from gz.msgs.inertial_pb2 import Inertial
from robot_arm_control.mass_profile import apply

def param(node,service):
 client=node.create_client(GetParameters,service)
 try:
  if not client.wait_for_service(timeout_sec=5.):raise RuntimeError('Parameter service unavailable: '+service)
  req=GetParameters.Request();req.names=['robot_description'];future=client.call_async(req);rclpy.spin_until_future_complete(node,future,timeout_sec=8.)
  if not future.done() or not future.result():raise RuntimeError('Parameter query failed: '+service)
  return future.result().values[0].string_value
 finally:node.destroy_client(client)
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--profile',choices=['baseline','realistic'],required=True);args=ap.parse_args();rclpy.init();node=ROSNode('batch18a_read_only_inertia');gz=GazeboNode()
 try:
  moveit=ET.fromstring(param(node,'/move_group/get_parameters'));rsp=ET.fromstring(param(node,'/robot_state_publisher/get_parameters'))
  original=ROOT/'src/six_dof_robot_description/urdf/robot_fourbar_moveit.urdf';expected=ET.fromstring(apply(original.read_text(),args.profile))
  def values(root):
   out={}
   for link in root.findall('link'):
    i=link.find('inertial')
    if i is not None:out[link.get('name')]=[float(i.find('mass').get('value')),*[float(x) for x in i.find('origin').get('xyz').split()],*[float(i.find('inertia').get(k)) for k in ('ixx','ixy','ixz','iyy','iyz','izz')]]
   return out
  exp=values(expected);a=values(moveit);b=values(rsp)
  assert exp.keys()==a.keys()==b.keys()
  assert max(abs(x-y) for name in exp for x,y in zip(exp[name],a[name]))<1e-10
  assert max(abs(x-y) for name in exp for x,y in zip(exp[name],b[name]))<1e-10
  gazebo=ROOT/'src/six_dof_robot_description/urdf/robot_fourbar_moveit_gazebo.urdf'
  with tempfile.NamedTemporaryFile(mode='w',suffix='.urdf') as f:
   f.write(apply(gazebo.read_text(),args.profile));f.flush();sdf=subprocess.run(['gz','sdf','-p',f.name],capture_output=True,text=True,check=True,timeout=30).stdout
  sdfroot=ET.fromstring(sdf);model=sdfroot.find('.//model');expected_links={l.get('name'):l for l in model.findall('link') if l.find('inertial/mass') is not None}
  ok,scene=gz.request('/world/empty/scene/info',Empty(),Empty,Scene,4000);ok2,state=gz.request('/world/empty/state',Empty(),Empty,SerializedStepMap,4000)
  if not ok or not ok2:raise RuntimeError('Gazebo scene or state readback unavailable')
  robot=next(m for m in scene.model if m.name=='robotic_arm');links={l.name:l for l in robot.link};out={}
  for name,link in expected_links.items():
   item=state.state.entities[links[name].id].components.get(10878961313537687887)
   if item is None:raise RuntimeError('Gazebo inertial component unavailable for '+name)
   actual=Inertial();actual.ParseFromString(item.component);expected_mass=float(link.find('inertial/mass').text)
   ia=link.find('inertial/inertia');keys=('ixx','ixy','ixz','iyy','iyz','izz');differences=[abs(getattr(actual,k)-float(ia.find(k).text)) for k in keys]
   pose=[float(x) for x in link.findtext('inertial/pose','0 0 0 0 0 0').split()][:3];pos=[actual.pose.position.x,actual.pose.position.y,actual.pose.position.z]
   rpy=[float(x) for x in link.findtext('inertial/pose','0 0 0 0 0 0').split()][3:];q=actual.pose.orientation
   assert max(map(abs,rpy))<1e-12 and max(abs(q.x),abs(q.y),abs(q.z),abs(abs(q.w)-1))<1e-8,'Unexpected inertial orientation for '+name
   assert abs(actual.mass-expected_mass)<1e-9 and max(differences)<1e-9 and max(abs(x-y) for x,y in zip(pose,pos))<1e-8,(name,actual.mass,expected_mass,differences,pos,pose)
   out[name]={'mass_kg':actual.mass,'com_m':pos,'inertial_orientation_xyzw':[q.x,q.y,q.z,q.w],'inertia_kg_m2':{k:getattr(actual,k) for k in keys}}
  result={'profile':args.profile,'moveit_inertias_match':True,'robot_state_publisher_inertias_match':True,'gazebo_runtime_inertias_match_converted_sdf':True,'gazebo_links':out,'note':'Gazebo fixed-joint lumping combines gripper servo mass with link_5.'}
  (HERE/f'runtime_{args.profile}.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True)
 finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
