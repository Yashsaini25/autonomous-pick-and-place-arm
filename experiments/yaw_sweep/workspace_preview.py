"""Bounded planning study. Each fixture and object pose lives in a private scene."""
import csv
import math
from copy import deepcopy

from preview import HERE, INITIAL, SUPPORT_XY, face_distance, held, np, p, rclpy, set_yaw, yaw_of
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject

YAWS = tuple(range(-45, 46, 5))
TILTS = (0, 10, 20, 30)
BOXES = ('finger_1', 'finger_2')


def wrap(deg):
    return (deg + 180) % 360 - 180


def fixture(scene, x, y, yaw):
    s = deepcopy(scene)
    objects = {o.id: o for o in s.world.collision_objects}
    cube, support = objects[held.CUBE_ID], objects[held.SUPPORT_ID]
    for obj in (cube, support):
        obj.pose.position.x, obj.pose.position.y = x, y
    cube.pose.position.z = .05
    set_yaw(cube.pose, yaw)
    return s, cube, support


def transform(local, q):
    local.set_current_state(q)
    return held.pose_transform(local.current_state.get_pose(held.TOOL_LINK))


class Study:
    def __init__(self, node):
        self.node = node
        self.shared = node.scene()
        self.seed, self.jaw = p.load_pick_inputs()
        self.shared.robot_state = p.state_at(self.shared.robot_state, INITIAL, self.jaw(1.))
        self.base = self.shared.robot_state
        self.model, self.kin = held.load_models(node.call, self.base)
        self.upper = self.kin.high.copy()
        self.upper[1] = min(self.upper[1], math.radians(42.))
        self.kin.high[1] = self.upper[1] - math.radians(.04)
        self.boxes = []
        for name in BOXES:
            box = self.kin.model.find(f"link[@name='{name}']/collision")
            self.boxes.append((name, p.origin(box.find('origin')),
                               p.vector(box.find('geometry/box').get('size'))/2))

    def state(self, q, grip=None):
        return p.state_at(self.base, q, grip)

    def reach(self, center):
        """Coarse complete yaw circle, then half-degree refinement near accepted IK."""
        found = {}
        for angles in (tuple(range(-180, 180, 5)), None):
            if angles is None:
                angles = sorted({wrap(a + step/2) for a in found
                                 for step in range(-10, 11)} - set(found))
            for a in angles:
                rad = math.radians(a)
                axis = np.array([math.cos(rad), math.sin(rad), 0.])
                nearest = min(found, key=lambda angle: abs(wrap(angle-a)), default=None)
                starts = [self.seed, np.array(INITIAL)]
                if nearest is not None and abs(wrap(nearest-a))<=6:
                    starts.insert(0, found[nearest][1])
                for seed in starts:
                    q = self.kin.solve(center, None, seed, 60, closing_axis=axis)
                    point, _, _, _, actual, _ = self.kin.fk(q, True)
                    if np.linalg.norm(point-center)<=.00015 and actual@axis>=math.cos(math.radians(1)):
                        found[a] = (axis, q)
                        break
        return found

    def along(self, q, axis, tilt, azimuth):
        center = self.kin.fk(q)[0]
        az = math.radians(azimuth)
        direction = np.array([math.cos(az), math.sin(az), 0.])*math.tan(math.radians(tilt))
        direction[2] = 1.
        knots = [q]
        for height in np.linspace(.002,.04,20):
            goal = center+height*direction
            j = self.kin.solve(goal,None,knots[-1],65,closing_axis=axis)
            point, _, _, _, actual, _ = self.kin.fk(j,True)
            if (np.linalg.norm(point-goal)>.00015 or actual@axis<math.cos(math.radians(1))
                    or max(abs(j-knots[-1]))>.12):
                return None
            knots.append(j)
        return np.array(knots)

    @staticmethod
    def directions(tilt):
        return (0,) if tilt==0 else tuple(range(0,360,30))

    def sampled_open(self, local, path):
        if path is None:
            return False
        for left,right in zip(path,path[1:]):
            for q in (left,(left+right)/2):
                if not p.clear(local,self.state(q)):
                    return False
        return p.clear(local,self.state(path[-1]))

    def pad_metrics(self, arm, opening, ct, face):
        pairs = []
        frames = self.kin.transforms(p.joint_values(self.state(arm,self.jaw(opening))))
        for name,origin,half in self.boxes:
            tf = np.linalg.solve(ct,frames[name]@origin)
            ang = math.degrees(math.acos(np.clip(abs(tf[face,0]),0,1)))
            pairs.append((ang,face_distance(tf,half,face),np.sign(tf[face,3])))
        return pairs

    def close(self, arm, axis, ct, face):
        # Fast exclusion before calling the production balanced-contact search.
        if min(max(m[0] for m in self.pad_metrics(arm,o,ct,face))
               for o in np.linspace(.24,.34,5)) > 2.1:
            return None
        try:
            arm,opening,state,gaps,lead=p.choose_balanced_grasp(
                self.kin,self.base,arm,axis,ct,self.jaw)
        except RuntimeError:
            return None
        metrics = self.pad_metrics(arm,opening,ct,face)
        if (metrics[0][2] == metrics[1][2] or
                any(a>1.6 or d<4 for a,d,_ in metrics)):
            return None
        return arm,opening,state,metrics

    def lift_and_close(self, scene, cube, support, closed):
        arm, opening, state, _ = closed
        close = p.local_scene(scene,self.model)
        for name in BOXES:
            close.allowed_collision_matrix.set_entry(name,held.CUBE_ID,True)
        ct=held.pose_transform(cube.pose)
        def sample(q):
            s=self.state(arm,dict(zip(p.GRIPPER,q)))
            gaps=p.finger_gaps(self.kin,s,ct)
            if (not p.clear(close,s) or min(gaps)<-.001 or
                    (min(gaps)<=0 and max(gaps)>.0002)):
                raise RuntimeError('Closure rejected')
        p.replay(p.timed_path([[0.]*len(p.GRIPPER),
                              [self.jaw(opening)[n] for n in p.GRIPPER]],p.GRIPPER,4.),
                 sample,.5,1.)
        ss=deepcopy(scene)
        ss.robot_state=state
        layout={held.CUBE_ID:deepcopy(cube.pose),held.SUPPORT_ID:support.pose}
        tool=held.read_tool_pose(self.node.call,state)
        first,_,attached=p.plan_initial_lift(ss,self.model,self.kin,tool,layout,self.upper)
        ss.robot_state=p.state_at(state,first.points[-1].positions)
        lifted_tool=held.read_tool_pose(self.node.call,ss.robot_state)
        xyz,q=held.composed_pose(lifted_tool,attached.object.pose)
        pos,ori=layout[held.CUBE_ID].position,layout[held.CUBE_ID].orientation
        pos.x,pos.y,pos.z=xyz
        ori.x,ori.y,ori.z,ori.w=q
        held.plan_vertical_move(ss,self.model,self.kin,lifted_tool,layout,.020)

    def transit(self, scene, cube, support, path, local, tilt, azimuth, axis):
        class PlanOnly:
            def action(_,kind,name,goal):
                if kind is not MoveGroup or name!='/move_action' or not goal.planning_options.plan_only:
                    raise RuntimeError('Unexpected request in preview')
                obj=deepcopy(support);obj.operation=CollisionObject.ADD
                goal.planning_options.planning_scene_diff.world.collision_objects.append(obj)
                return self.node.action(kind,name,goal)
        def clear(q):
            if np.any(q<self.kin.low-1e-7) or np.any(q>self.upper+1e-7) or not p.clear(local,self.state(q)):
                raise RuntimeError('Motion collision or limits')
        def transit_clear(q):
            # Transit can use the URDF position range as in the existing planner.
            if np.any(q<self.kin.low-1e-7) or np.any(q>self.kin.high+1e-7) or not p.clear(local,self.state(q)):
                # Permit the normal configured shoulder reserve only at contact.
                if np.any(q<self.kin.low-1e-7) or not p.clear(local,self.state(q)):
                    raise RuntimeError('Transit collision or limits')
        center=self.kin.fk(path[0])[0]
        rad=math.radians(azimuth)
        slope=np.array([math.cos(rad),math.sin(rad)])*math.tan(math.radians(tilt))
        def replay(q):
            clear(q)
            xyz,_,_,_,jaw,_=self.kin.fk(q,True)
            z=xyz[2]-center[2]
            if (not -.0002<=z<=.0402 or np.linalg.norm(xyz[:2]-center[:2]-z*slope)>.0002
                    or jaw@axis<math.cos(math.radians(1))):
                raise RuntimeError('Interpolation departed from the approach line')
        descent=p.timed_path(path[::-1],p.ARM,18.)
        p.replay(descent,replay,.07,.25)
        p.plan_transit(PlanOnly(),scene,cube,path[-1],transit_clear)

    def support_margin(self, scene, path):
        """Lower bound from a support box expanded on each face, in millimetres."""
        margin=0.
        for pad in (.5,1.,2.,4.,8.):
            ss=deepcopy(scene)
            obj=next(o for o in ss.world.collision_objects if o.id==held.SUPPORT_ID)
            obj.primitives[0].dimensions = [d + 2*pad/1000 for d in held.SUPPORT_SIZE]
            if not self.sampled_open(p.local_scene(ss,self.model),path):
                break
            margin=pad
        return margin

    def study(self,label,x,y,tilts,writer,file):
        reach=self.reach(np.array([x,y,.05]))
        print(label,'IK samples',len(reach),flush=True)
        cached={}
        for yaw in YAWS:
            scene,cube,support=fixture(self.shared,x,y,yaw)
            local=p.local_scene(scene,self.model)
            ct=held.pose_transform(cube.pose)
            results={tilt:dict(axes=[],reachable=0,chosen=None) for tilt in tilts}
            contenders=[]
            for a,(axis,q) in reach.items():
                if not p.clear(local,self.state(q)):
                    continue
                for tilt in tilts:
                    for az in self.directions(tilt):
                        key=(a,tilt,az)
                        if key not in cached:
                            cached[key]=self.along(q,axis,tilt,az)
                        path=cached[key]
                        if path is not None:
                            results[tilt]['reachable']+=1
                            if self.sampled_open(local,path):
                                actual=self.kin.fk(q,True)[4]
                                results[tilt]['axes'].append(wrap(math.degrees(math.atan2(actual[1],actual[0]))))
                                break
                normal=min((abs(wrap(a-yaw-90*i)), i%2) for i in range(4))
                if normal[0]<=3.1 and any(row['axes'] for row in results.values()):
                    closed=self.close(q,axis,ct,normal[1])
                    if closed:
                        rank=min(m[1] for m in closed[3]),-max(m[0] for m in closed[3])
                        contenders.append((rank, a, axis, closed))
            for _,a,axis,closed in sorted(contenders,key=lambda v:-v[0][0]):
                try:
                    self.lift_and_close(scene,cube,support,closed)
                except RuntimeError:
                    continue
                for tilt,row in results.items():
                    if row['chosen'] is not None:
                        continue
                    for az in self.directions(tilt):
                        path=self.along(closed[0],axis,tilt,az)
                        if not self.sampled_open(local,path):
                            continue
                        try:
                            self.transit(scene,cube,support,path,local,tilt,az,axis)
                        except RuntimeError:
                            continue
                        actual=self.kin.fk(closed[0],True)[4]
                        pads=closed[3]
                        row['chosen']=(math.degrees(math.atan2(actual[1],actual[0])),az,
                                       pads[0][0],pads[1][0],pads[0][1],pads[1][1],
                                       self.support_margin(scene,path))
                        break
                if all(row['chosen'] is not None for row in results.values()):
                    break
            for tilt,row in results.items():
                axes=row['axes'];good=row['chosen']
                writer.writerow([label,x,y,yaw,tilt,len(reach),row['reachable'],len(axes),
                                 min(axes) if axes else '',max(axes) if axes else '',
                                 'yes' if good else 'no',*(good or ['']*7)])
            file.flush()
            print(label,yaw,[(t,len(r['axes']),r['chosen'] is not None) for t,r in results.items()],flush=True)


def main():
    node=p.ResetPickStart('workspace_yaw_preview')
    try:
        ss=Study(node)
        with (HERE/'workspace_preview.csv').open('x',newline='') as file:
            writer=csv.writer(file,lineterminator='\n')
            writer.writerow('position x_m y_m cube_yaw_deg tilt_deg ik_yaw_samples approach_ik_paths_considered open_approach_yaw_samples jaw_min_deg jaw_max_deg passing_grasp passing_jaw_deg approach_azimuth_deg pad1_deg pad2_deg edge1_mm edge2_mm support_buffer_mm'.split())
            ss.study('saved',*SUPPORT_XY,TILTS,writer,file)
            for ri,radius in enumerate((.125,.155,.185),1):
                for ai,deg in enumerate((56,67,78),1):
                    a=math.radians(deg)
                    ss.study(f'R{ri}A{ai}',radius*math.cos(a),radius*math.sin(a),(0,),writer,file)
    finally:
        node.destroy_node()


if __name__=='__main__':
    rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    try:
        main()
    finally:
        rclpy.shutdown()
