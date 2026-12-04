"""Gazebo and MoveIt transport for identity-aware reset."""
import json
import math
from pathlib import Path
import subprocess
import sys
from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.entity_pb2 import Entity
from gz.msgs.entity_factory_pb2 import EntityFactory
from gz.transport import Node as GazeboNode
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive
from sim_probe import gazebo_scene
from restore_scene import read_poses
from restore_cylinder_scene import WORLD,sdf,verify_pose,available_memory
from scene_reconcile import ReadbackUnavailable

PROBE = Path(__file__).resolve().parents[3] / 'scripts' / 'sim_probe.py'

class Backend:
    def __init__(self,node,gz, *, fresh_readback=False, fresh_transactions=False):
        self.node=node
        self.fresh_readback = fresh_readback
        self.fresh_transactions = fresh_transactions
        # Keep reset requests and independent readback off the long-lived
        # pose-subscription node, whose scene queries intermittently timed out.
        self.gz=GazeboNode();self.reader=GazeboNode()
    def check(self):
        available_memory()
        watch=getattr(self.node,'memory_watch',None)
        if watch:watch.check()
    def gazebo_names(self):
        self.check()
        if self.fresh_readback:
            # Read the same scene service from a separate transport process.
            # A timeout or malformed response can never establish absence.
            try:
                probe = subprocess.run([sys.executable, str(PROBE), 'gazebo-models'],
                                       capture_output=True, text=True, timeout=6., check=True)
                names = json.loads(probe.stdout)
            except (subprocess.SubprocessError, OSError, ValueError) as error:
                raise ReadbackUnavailable(f'Fresh Gazebo scene probe failed: {error}') from error
            if (not isinstance(names, list) or not all(isinstance(name, str) for name in names)
                    or not {'robotic_arm', 'ground_plane'}.issubset(names)):
                raise ReadbackUnavailable('Fresh Gazebo scene probe lacks the arm or ground')
            return set(names)
        try:return {m.name for m in gazebo_scene(self.reader).model}
        except RuntimeError as error:
            if 'did not answer' in str(error):raise ReadbackUnavailable(str(error)) from error
            raise
    def moveit_names(self):
        self.check();return {o.id for o in self.node.scene().world.collision_objects}
    def _gazebo_transaction(self, operation, request, kind):
        self.check()
        if self.fresh_transactions:
            try:
                result = subprocess.run(
                    [sys.executable, str(PROBE.with_name('gazebo_scene_operation.py')), operation],
                    input=request.SerializeToString(), capture_output=True, check=True, timeout=7.)
            except (subprocess.SubprocessError, OSError):
                # The request may have reached Gazebo. Leave reconciliation to the ledger.
                return False
            return result.stdout.strip() == b'confirmed'
        ok, reply = self.gz.request(f'{WORLD}/{operation}', request, kind, Boolean, 5000)
        return bool(ok and reply.data)

    def remove(self,name):
        return self._gazebo_transaction('remove', Entity(name=name,type=Entity.MODEL), Entity)

    def spawn(self,spec):
        request = EntityFactory(name=spec.name,sdf=sdf(spec),allow_renaming=False)
        return self._gazebo_transaction('create', request, EntityFactory)

    def verify_gazebo(self,spec):
        self.check()
        observed=read_poses(self.reader,{spec.name},settle_seconds=1.)[spec.name]
        verify_pose(spec.name,observed,spec.xyz,spec.yaw)
        try:matches=[m for m in gazebo_scene(self.reader).model if m.name==spec.name]
        except RuntimeError as error:
            if 'did not answer' in str(error):raise ReadbackUnavailable(str(error)) from error
            raise
        if len(matches)!=1:raise RuntimeError('Cylinder instance missing or duplicated')
        visuals=[v for link in matches[0].link for v in link.visual]
        palette={'red':(.85,.10,.10),'green':(.10,.80,.10),'blue':(.10,.30,.90)}
        if not visuals:raise RuntimeError('Cannot verify cylinder colour')
        col=visuals[0].material.diffuse
        if max(abs(a-b) for a,b in zip((col.r,col.g,col.b),palette[spec.color]))>.02:
            raise RuntimeError('Cylinder colour does not match sampled colour')
        return observed
    def _apply(self,obj):
        self.check()
        req=ApplyPlanningScene.Request();req.scene.is_diff=True
        req.scene.world.collision_objects=[obj]
        return self.node.call(ApplyPlanningScene,'/apply_planning_scene',req,timeout=8.).success
    def remove_moveit(self,name):
        if name in self.moveit_names():
            try:confirmed=self._apply(CollisionObject(id=name,operation=CollisionObject.REMOVE))
            except (TimeoutError,RuntimeError):confirmed=False
            if not confirmed:
                # The old ID will never be reused; absence is verified separately.
                return False
        return True
    def add_moveit(self,spec,observed):
        pose=Pose();pose.position.x=observed.position.x;pose.position.y=observed.position.y;pose.position.z=observed.position.z
        pose.orientation.x=observed.orientation.x;pose.orientation.y=observed.orientation.y
        pose.orientation.z=observed.orientation.z;pose.orientation.w=observed.orientation.w
        offset=Pose();offset.orientation.w=1.
        obj=CollisionObject(id=spec.name,operation=CollisionObject.ADD);obj.header.frame_id='world';obj.pose=pose
        obj.primitives=[SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=list(spec.sizes))];obj.primitive_poses=[offset]
        try:confirmed=self._apply(obj)
        except (TimeoutError,RuntimeError):confirmed=False
        return confirmed
    def verify_moveit(self,spec,observed):
        self.check()
        obj=next((x for x in self.node.scene().world.collision_objects if x.id==spec.name),None)
        if obj is None:raise ReadbackUnavailable('MoveIt cylinder absent after sync')
        verify_pose(spec.name,obj.pose,spec.xyz,spec.yaw)
        if (len(obj.primitives)!=1 or obj.primitives[0].type!=SolidPrimitive.CYLINDER or
                list(obj.primitives[0].dimensions)!=list(spec.sizes)):
            raise RuntimeError('MoveIt cylinder geometry mismatch')
        if math.dist((obj.pose.position.x,obj.pose.position.y,obj.pose.position.z),
                     (observed.position.x,observed.position.y,observed.position.z))>.0001:
            raise RuntimeError('Gazebo and MoveIt cylinder poses differ')
