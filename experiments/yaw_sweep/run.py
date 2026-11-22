"""Run the approved Gazebo yaw sweep using measured stage endpoints."""
import csv
import math
import subprocess
import threading
from copy import deepcopy

from preview import HERE, INITIAL, candidates, held, np, p, rclpy, set_yaw, yaw_of
from robot_arm_control import run_measured_pick as runner
from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport import Node as GazeboNode

FIELDS = """trial cube_yaw_measured heading jaw_axis_yaw pad_angle_f1 pad_angle_f2
edge_dist_f1_mm edge_dist_f2_mm closure_shift_mm closure_rotation_deg rise_5mm_mm
rise_total_mm outcome notes clearance_after_lowering_mm yaw_after_lowering_deg""".split()


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


class Sweep:
    def __init__(self, node):
        self.node = node
        self.seed, self.jaw = p.load_pick_inputs()
        runner.require_gazebo(node)
        self.scene = node.scene()
        self.objects = {o.id: o for o in self.scene.world.collision_objects}
        held._check_box(self.objects[held.CUBE_ID], held.CUBE_SIZE)
        held._check_box(self.objects[held.SUPPORT_ID], held.SUPPORT_SIZE)
        require('ground_plane' in self.objects and not self.scene.world.octomap.octomap.data
                and not self.scene.allowed_collision_matrix.default_entry_names
                and all(x.padding == 0 for x in self.scene.link_padding)
                and all(x.scale == 1 for x in self.scene.link_scale), 'Unexpected MoveIt scene')
        self.model, self.kin = held.load_models(node.call, self.state())
        self.escaped = threading.Event()
        self.transport = GazeboNode()
        self.transport.subscribe(Pose_V, '/world/empty/pose/info', self.watch_footprint)

    def watch_footprint(self, message):
        poses = {p.name: p for p in message.pose if p.name in (held.CUBE_ID, held.SUPPORT_ID)}
        if len(poses) != 2:
            return
        raw = poses[held.CUBE_ID]
        support = poses[held.SUPPORT_ID].position
        pose = held.Pose()
        for field in ('x', 'y', 'z'):
            setattr(pose.position, field, getattr(raw.position, field))
        for field in ('x', 'y', 'z', 'w'):
            setattr(pose.orientation, field, getattr(raw.orientation, field))
        try:
            cube = held.pose_transform(pose)
        except ValueError:
            self.escaped.set()
            return
        if not self.on_support(cube, np.array([support.x, support.y])):
            self.escaped.set()

    @staticmethod
    def on_support(cube, support_xy):
        footprint = abs(cube[:2, 3] - support_xy) + abs(cube[:2, :3]) @ (np.array(held.CUBE_SIZE)/2)
        return np.all(footprint <= np.asarray(held.SUPPORT_SIZE[:2])/2)

    def state(self):
        return runner.read_scene(self.node, self.scene).robot_state

    def measure(self):
        layout = held.read_gazebo_poses()
        support = held.pose_transform(layout[held.SUPPORT_ID])
        cube = held.pose_transform(layout[held.CUBE_ID])
        require(np.allclose(support, held.pose_transform(self.objects[held.SUPPORT_ID].pose),
                            atol=.0001), 'Support pose changed')
        require(not self.escaped.is_set() and self.on_support(cube, support[:2, 3]),
                'Cube left support footprint or Gazebo reported an invalid cube pose')
        return layout

    @staticmethod
    def clearance(layout):
        return held.cube_clearance(held.pose_transform(layout[held.CUBE_ID]), layout[held.SUPPORT_ID])

    def ready(self):
        joints = p.joint_values(self.state())
        require(max(abs(joints[x]-q) for x, q in zip(p.ARM, INITIAL)) <= .002 and
                max(abs(joints[x]) for x in p.GRIPPER) < .01, 'Arm or gripper is not ready')
        layout = self.measure()
        require(abs(self.clearance(layout)) < .00015, 'Cube is not seated')
        return layout

    def restore_yaw(self, degrees):
        before = self.ready()
        pose = before[held.CUBE_ID]
        x, y, z = runner.position(pose)
        set_yaw(pose, degrees)
        q = pose.orientation
        req = (f'name: "{held.CUBE_ID}" position {{ x: {x} y: {y} z: {z} }} '
               f'orientation {{ z: {q.z} w: {q.w} }}')
        result = subprocess.run(['gz', 'service', '-s', '/world/empty/set_pose',
                                 '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                                 '--timeout', '5000', '--req', req],
                                capture_output=True, text=True, check=True, timeout=10)
        require('data: true' in result.stdout, 'Gazebo yaw update failed')
        measured = self.ready()
        transform = held.pose_transform(measured[held.CUBE_ID])
        require(abs(yaw_of(transform)-degrees) < .1 and
                np.linalg.norm(transform[:3, 3]-[x,y,z]) < .0001,
                'Cube pose changed unexpectedly during yaw update')
        return measured

    def stage(self, label, path, layout, *, gripper=False):
        runner.read_stable_layout(layout)
        require(not self.escaped.is_set(), 'Cube left support footprint before stage')
        joints = p.joint_values(self.state())
        fixed = p.ARM if gripper else p.GRIPPER
        result = runner.execute_stage(self.node, self.scene, label, path, gripper=gripper,
                                      fixed_joints={name:joints[name] for name in fixed})
        return result, self.measure()

    def recover(self, row=None, *, initial=False):
        layout = self.measure()
        state = self.state()
        joints = p.joint_values(state)
        arm = np.array([joints[x] for x in p.ARM])
        if max(abs(joints[x]-v) for x,v in zip(p.ARM, INITIAL)) <= .002 and max(abs(joints[x]) for x in p.GRIPPER) < .01:
            self.ready()
            return
        cube = deepcopy(self.objects[held.CUBE_ID])
        cube.pose = layout[held.CUBE_ID]
        tool = held.read_tool_pose(self.node.call, state)
        gap = self.clearance(layout)
        require(-.00015 <= gap < .027 and
                np.linalg.norm(runner.position(tool)[:2]-runner.position(cube.pose)[:2]) < .001 and
                abs(tool.position.z-cube.pose.position.z) < .0065,
                'Unexpected state before release')
        if initial:
            require(gap < .002, f'Initial drop exceeds the approved 2 mm: {gap*1000:.3f} mm')
        if gap > .00065 and not initial:
            require(np.linalg.norm(runner.position(tool)-runner.position(cube.pose)) < .0007,
                    'Unexpected held cube alignment')
            attached, relative = p.attach_to_grasp(cube, tool)
            local = p.local_scene(self.scene, self.model, carrying=True)
            start, direction, *_ = self.kin.fk(arm)
            knots = [arm]
            for depth in np.linspace(0., gap-.0005, 61)[1:]:
                target = start - [0,0,depth]
                q = self.kin.solve(target, direction, knots[-1], 100)
                require(np.linalg.norm(self.kin.fk(q)[0]-target)<.0001 and
                        max(abs(q-knots[-1]))<.04, 'Lowering IK failed')
                knots.append(q)
            path = p.timed_path(knots, p.ARM, 24.)
            def check_lower(q):
                sample = p.state_at(state,q)
                sample.attached_collision_objects = [attached]
                require(p.clear(local,sample) and np.all(q>=self.kin.low) and
                        np.all(q<=self.kin.high) and q[1]<=math.radians(42),
                        'Predicted lowering collision or joint limit')
                tf = held.pose_transform(local.current_state.get_pose(held.TOOL_LINK))
                require(held.cube_clearance(tf@relative,layout[held.SUPPORT_ID])>.0002
                        and np.linalg.norm(tf[:2,3]-start[:2])<.0002, 'Lowering clearance failed')
            p.replay(path,check_lower,.07,.25)
            state,layout = self.stage('lower to 0.5 mm release clearance',path,layout)
            joints=p.joint_values(state)
            arm=np.array([joints[x] for x in p.ARM])
        release_gap = self.clearance(layout)
        release_yaw = yaw_of(held.pose_transform(layout[held.CUBE_ID]))
        if row is not None:
            row.update(clearance_after_lowering_mm=1000*release_gap,
                       yaw_after_lowering_deg=release_yaw)
        require(release_gap <= .003, f'Release clearance {1000*release_gap:.3f} mm exceeds 3 mm')
        snapshot=deepcopy(self.scene)
        next(o for o in snapshot.world.collision_objects if o.id==held.CUBE_ID).pose=layout[held.CUBE_ID]
        local=p.local_scene(snapshot,self.model)
        for finger in ('finger_1','finger_2'):
            local.allowed_collision_matrix.set_entry(finger,held.CUBE_ID,True)
        path=p.timed_path([[joints[x] for x in p.GRIPPER],[self.jaw(1.)[x] for x in p.GRIPPER]],p.GRIPPER,4.)
        def check_open(q):
            sample=p.state_at(state,arm,dict(zip(p.GRIPPER,q)))
            require(p.clear(local,sample) and min(p.finger_gaps(self.kin,sample,held.pose_transform(layout[held.CUBE_ID])))>=-.001,
                    'Predicted opening collision')
        p.replay(path,check_open,.5,1.)
        state,layout=self.stage('release cube',path,layout,gripper=True)
        require(abs(self.clearance(layout))<.00015,'Cube did not settle after release')
        cube.pose=layout[held.CUBE_ID]
        next(o for o in snapshot.world.collision_objects if o.id==held.CUBE_ID).pose=cube.pose
        local=p.local_scene(snapshot,self.model)
        def check_arm(q):
            require(np.all(q>=self.kin.low) and np.all(q<=self.kin.high) and
                    p.clear(local,p.state_at(state,q)), 'Predicted retreat or return collision')
        saved=p.deserialize_message((p.DATA/'descent_plan.cdr').read_bytes(),p.MotionPlanResponse)
        pre=saved.trajectory.joint_trajectory.points[0].positions
        joints=p.joint_values(state)
        arm=np.array([joints[x] for x in p.ARM])
        retreat=p.timed_path([arm,pre],p.ARM,14.)
        height=self.kin.fk(arm)[0][2]
        def check_retreat(q):
            nonlocal height
            check_arm(q)
            z=self.kin.fk(q)[0][2]
            require(z>=height-1e-6,'Retreat moves downward')
            height=max(height,z)
        p.replay(retreat,check_retreat,.12,.3)
        state,layout=self.stage('retreat',retreat,layout)
        snapshot.robot_state=state
        home,_=p.plan_transit(self.node,snapshot,cube,np.array(INITIAL),check_arm)
        self.stage('return to ready',home,layout)
        self.ready()

    def trial(self, row, yaw, heading=None):
        layout=self.restore_yaw(yaw)
        row['cube_yaw_measured']=yaw_of(held.pose_transform(layout[held.CUBE_ID]))
        row['notes'] += '; measured start XYZ (m) ' + str(runner.position(layout[held.CUBE_ID]).round(7).tolist())
        scene=runner.read_scene(self.node,self.scene)
        plans=[(m,plan) for m,plan in candidates(self.node,scene,layout,self.seed,self.jaw)
               if plan and (heading is None or m['heading'] == heading)]
        if not plans:
            row['outcome']='no valid grasp'
            return
        def rank(item):
            m,_=item
            return min(m['edge_dist_f1_mm'],m['edge_dist_f2_mm']),-max(m['pad_angle_f1'],m['pad_angle_f2'])
        metrics,plan=max(plans,key=rank)
        row.update({key:value for key,value in metrics.items() if key in FIELDS})
        paths=plan['stages']
        _,pre=self.stage('transit to pre-grasp',paths['transit'],layout)
        runner.read_stable_layout(layout)
        state,before=self.stage('descent',paths['descent'],pre)
        runner.read_stable_layout(layout)
        tool=held.read_tool_pose(self.node.call,state)
        cube=before[held.CUBE_ID]
        offset=np.asarray(plan['grasp_xyz_m'])-np.asarray(plan['cube_xyz_m'])
        require(np.linalg.norm(runner.position(tool)-runner.position(cube)-offset)<.0004,
                'Unexpected tool position at closure')
        state,closed=self.stage('close',paths['close'],before,gripper=True)
        shift,rotation=runner.pose_change(cube,closed[held.CUBE_ID])
        row.update(closure_shift_mm=1000*shift,closure_rotation_deg=math.degrees(rotation))
        require(abs(self.clearance(closed))<.00015,'Cube unexpectedly off its seat after closure')
        gaps=p.finger_gaps(self.kin,state,held.pose_transform(closed[held.CUBE_ID]))
        require(min(gaps)>=-.001, 'Unexpected finger penetration')
        measured=runner.read_scene(self.node,self.scene)
        tool=held.read_tool_pose(self.node.call,measured.robot_state)
        upper=self.kin.high.copy()
        upper[1]=min(upper[1],math.radians(42))
        first,_,_=p.plan_initial_lift(measured,self.model,self.kin,tool,closed,upper)
        state,raised=self.stage('first 5 mm lift',first,closed)
        rise=1000*(raised[held.CUBE_ID].position.z-closed[held.CUBE_ID].position.z)
        row.update(rise_5mm_mm=rise,rise_total_mm=rise)
        if rise<4.:
            row.update(outcome='failed lift')
            row['notes'] += '; less than 4 mm of rise after initial lift'
            self.recover(row)
            return
        measured=runner.read_scene(self.node,self.scene)
        tool=held.read_tool_pose(self.node.call,measured.robot_state)
        path,_=held.plan_vertical_move(measured,self.model,self.kin,tool,raised,.02)
        state,final=self.stage('extra 20 mm lift',path,raised)
        total=1000*(final[held.CUBE_ID].position.z-closed[held.CUBE_ID].position.z)
        row['rise_total_mm']=total
        tool=held.read_tool_pose(self.node.call,state)
        passed = abs(total-rise-20)<1.5 and self.clearance(final)>.020 and np.linalg.norm(runner.position(tool)-runner.position(final[held.CUBE_ID]))<.0007
        row['outcome'] = 'pass' if passed else 'failed lift'
        if not passed:
            row['notes'] += '; cube did not follow the full lift'
        self.recover(row)


def main():
    node=p.ResetPickStart('yaw_sweep')
    sweep = None
    try:
        require(len((HERE/'phase0.jsonl').read_text().splitlines())==9,'Phase 0 must complete first')
        sweep=Sweep(node)
        results = HERE/'results.csv'
        with results.open(newline='') as previous:
            reader = csv.DictReader(previous)
            historical = list(reader)
            require('clearance_after_lowering_mm' not in reader.fieldnames,
                    'Batch 2 has already started')
        require(not (HERE/'batch1-results.csv').exists(), 'Batch 1 backup already exists')
        (HERE/'batch1-results.csv').write_bytes(results.read_bytes())
        with results.open('w',newline='') as file:
            writer=csv.DictWriter(file,FIELDS)
            writer.writeheader()
            writer.writerows(historical)
            file.flush()
            sweep.recover(initial=True)
            schedule = [(-2.5,None),(-2.5,None),(-4,None),(2,None),(-6,None),
                        (-8,None),(0,-3),(8,-10),(4,None),(6,None)]
            for i,(yaw,heading) in enumerate(schedule,1):
                row=dict(trial=f'B2.{i}',notes=f'target yaw {yaw:g}°')
                if heading is not None:
                    row['notes'] += f'; requested heading {heading:g}°'
                print('Starting',row,flush=True)
                try:
                    if yaw in (4,6):
                        row['outcome'] = 'no valid grasp'
                        row['notes'] += '; skipped using Phase 0; yaw was not set'
                    else:
                        sweep.trial(row,yaw,heading)
                except Exception as error:
                    row.setdefault('outcome', 'batch stopped')
                    row['notes'] += f'; batch stopped: {error}'
                    raise
                finally:
                    writer.writerow(row)
                    file.flush()
                    print(row,flush=True)
            restored = sweep.restore_yaw(-2.5)
            print('Restored yaw',yaw_of(held.pose_transform(restored[held.CUBE_ID])),flush=True)
    finally:
        if sweep is not None:
            sweep.transport.unsubscribe('/world/empty/pose/info')
        node.destroy_node()


if __name__=='__main__':
    rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs'])
    try:
        main()
    finally:
        rclpy.shutdown()
