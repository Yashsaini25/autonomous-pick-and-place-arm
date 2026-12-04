"""Bounded pickup/carry candidate selection for private planning scenes."""
import json, math, os, time
from copy import deepcopy
from itertools import chain
from pathlib import Path
import numpy as np
from rclpy.serialization import serialize_message

class PlanningExhausted(RuntimeError):
    pass

def choose(preview, x, y, fixtures, destination, c, P, *, mode='improved',
           max_candidates=10, wall_budget_s=180., evidence_dir=None, check=lambda:None, prepared=None):
    """Try the existing picker first; then search distinct full pickup/carry plans.

    Wall budget is checked between candidates; individual existing MoveGroup calls
    retain their own finite timeouts and checked cancellation.
    """
    if mode not in ('baseline','improved'): raise ValueError('Unknown planner mode')
    start=time.monotonic(); reasons=[]; seen=[]; examined=0
    def guard():
        check()
        if time.monotonic()-start >= wall_budget_s:
            raise PlanningExhausted('Candidate planning wall budget exhausted')
    pickup_wall = 0.
    carry_wall = 0.
    def carry(pickup):
        nonlocal carry_wall
        started = time.monotonic()
        guard();ik=pickup[0];original_solve=getattr(ik,'solve',None)
        if original_solve is not None:
            def checked_solve(*args,**kwargs):
                guard();return original_solve(*args,**kwargs)
            ik.solve=checked_solve
        try:
            planned,route=preview.evaluate((0,0,*destination.xyz[:2]),pickup,fixtures,destination.yaw)
            guard();return planned,route
        finally:
            carry_wall += time.monotonic() - started
            if original_solve is not None:ik.solve=original_solve
    # Keep the fast picker, but bound and record each candidate it validates.
    original_task=c.task_pick;original_replay=P.replay;fast_count=[0];replay_count=[0]
    task_options = {'preclose_scenes': []} if prepared is not None else {}
    def run_task(node,scene,model,geometry,target,balance):
        return original_task(node,scene,model,geometry,target,balance,**task_options)
    fast_options = dict(task_options)
    if not getattr(preview, 'distance', True):
        fast_options['distance'] = False
    directory=Path(evidence_dir) if evidence_dir else None
    if directory:directory.mkdir(parents=True,exist_ok=True)
    def fast_task(node,scene,model,geometry,target,balance):
        guard()
        q=np.asarray(balance['arm'])
        if mode=='improved' and any(np.max(np.abs(q-old))<.02 for old in seen):
            raise c.Rejected('Numerically duplicate candidate')
        if mode=='improved' and fast_count[0]>=max_candidates:
            raise PlanningExhausted('Candidate count budget exhausted in fast path')
        fast_count[0]+=1;replay_count[0]=0;seen.append(q.copy())
        if directory:
            prefix=f'fast_{fast_count[0]:02}'
            (directory/f'{prefix}.scene.cdr').write_bytes(serialize_message(scene))
            (directory/f'{prefix}.grasp.json').write_text(json.dumps({'arm':np.asarray(balance['arm']).tolist(),'axis':np.asarray(balance['axis']).tolist(),'angle':float(balance['angle'])})+'\n')
        try:
            return original_task(node,scene,model,geometry,target,balance,**fast_options)
        except c.Rejected as error:
            if directory:
                with (directory/'rejections.jsonl').open('a') as stream:
                    stream.write(json.dumps({'candidate':prefix,'reason':str(error),'wall_unix_s':time.time()})+'\n');stream.flush();os.fsync(stream.fileno())
            raise
    def fast_replay(path,inspect,*args):
        guard();replay_count[0]+=1
        if directory:(directory/f'fast_{fast_count[0]:02}.trajectory_{replay_count[0]:02}.cdr').write_bytes(serialize_message(path))
        return original_replay(path,inspect,*args)
    original_candidates=preview.geometry.candidates;cached_candidates=[]
    remaining_candidates = None
    def cache_candidates(*args, **kwargs):
        nonlocal remaining_candidates
        remaining_candidates = iter(original_candidates(*args, **kwargs))
        for candidate in remaining_candidates:
            guard();cached_candidates.append(candidate);yield candidate
    preview.geometry.candidates=cache_candidates
    c.task_pick=fast_task;P.replay=fast_replay
    try:
        initial=None
        for _ in range(3 if mode=='baseline' else 1):
            try:
                started = time.monotonic()
                options = {'lazy_candidates': True} if prepared is not None else {}
                initial=preview.pickup(x,y,fixtures,**options)
                break
            except c.Rejected as e:
                reasons.append('initial pickup: '+str(e))
                guard()
            finally:
                pickup_wall += time.monotonic() - started
        if initial is not None:
            initial_q=np.asarray(initial[4]['arm'])
            if not any(np.max(np.abs(initial_q-old))<.02 for old in seen):seen.append(initial_q.copy())
            planned,route=carry(initial)
            if planned['full_preview']:
                if prepared is not None:
                    prepared['path'] = route[0]
                return initial,planned,{'mode':mode,'examined':fast_count[0],'fallback':False,
                    'wall_s':time.monotonic()-start,'pickup_wall_s':pickup_wall,'release_preview_wall_s':carry_wall}
            reasons.append('initial carry: '+planned.get('reason','unknown'))
            if directory:
                with (directory/'rejections.jsonl').open('a') as stream:
                    stream.write(json.dumps({'candidate':f'fast_{fast_count[0]:02}','reason':reasons[-1],'wall_unix_s':time.time()})+'\n');stream.flush();os.fsync(stream.fileno())
    finally:
        c.task_pick=original_task;P.replay=original_replay;preview.geometry.candidates=original_candidates
    examined=fast_count[0]
    if mode=='baseline':raise PlanningExhausted('Baseline planning failed: '+' | '.join(reasons))
    guard()
    target=c.cylinder(x,y);target.id=preview.cylinder_id
    center=np.array((x,y,.05));natural=math.atan2(y,x)-math.radians(65.);cap=math.radians(41.96)
    scene=c.scene_with(preview.live,preview.table,target,*fixtures,omit=preview.replaced);scene.robot_state=preview.initial
    removed=({c.held.CUBE_ID,c.held.SUPPORT_ID}|preview.replaced)&{o.id for o in preview.live.world.collision_objects}
    added=(preview.table,target,*fixtures);removed-={o.id for o in added}
    preview.node.private_world=[c.CollisionObject(id=n,operation=c.CollisionObject.REMOVE) for n in sorted(removed)]+list(added)
    search_meta={}
    def wide_candidates():
        # Batch 17A's bounded deterministic orientation/seed sweep.  The
        # 41.96-degree cap is maintained for every IK solve.
        kin=preview.kin
        seeds=[preview.seed,preview.geometry.current,np.zeros_like(preview.geometry.current)]
        for joint,delta in ((0,.3),(0,-.3),(2,.3),(2,-.3)):
            seed=preview.seed.copy();seed[joint]=np.clip(seed[joint]+delta,kin.low[joint],kin.high[joint]);seeds.append(seed)
        for offset in (0,10,-10,20,-20,25,-25,35,-35,45,-45,60,-60):
            angle=natural+math.radians(offset);axis=np.array([math.cos(angle),math.sin(angle),0.])
            for index,seed in enumerate(seeds):
                check()
                if time.monotonic()-start >= wall_budget_s:return
                old=kin.high[1];kin.high[1]=min(old,cap)
                try:q=kin.solve(center,None,seed,75,closing_axis=axis)
                finally:kin.high[1]=old
                actual,_,_,_,closing,_=kin.fk(q,True)
                search_meta.clear();search_meta.update(offset_deg=offset,seed_index=index,seed_rad=seed.tolist())
                yield float(np.linalg.norm(actual-center)),bool(closing@axis>=math.cos(math.radians(1.))),angle,axis,q
    nominals = (chain(cached_candidates, remaining_candidates) if remaining_candidates is not None
                else original_candidates(center,natural,cap))
    candidates=chain(nominals,wide_candidates())
    best=None
    for nominal in candidates:
        try:guard()
        except PlanningExhausted:
            if best is not None:break
            raise
        if not nominal[1] or nominal[0]>.00015:continue
        try: balance=preview.geometry.balance(center,nominal,cap)
        except ValueError:continue
        q=np.asarray(balance['arm'])
        if any(np.max(np.abs(q-old))<.02 for old in seen):continue
        if examined>=max_candidates:break
        seen.append(q.copy());examined+=1
        prefix=f'candidate_{examined:02}'
        if directory:
            (directory/f'{prefix}.scene.cdr').write_bytes(serialize_message(scene))
            (directory/f'{prefix}.grasp.json').write_text(json.dumps({'arm':q.tolist(),'axis':balance['axis'].tolist(),'angle':float(balance['angle']),'close':float(balance['close']),'search':dict(search_meta)},indent=2)+'\n')
        original=P.replay;counter=[0];rejection=None
        def save_replay(path,inspect,*args):
            guard();counter[0]+=1
            if directory:(directory/f'{prefix}.trajectory_{counter[0]:02}.cdr').write_bytes(serialize_message(path))
            return original(path,inspect,*args)
        P.replay=save_replay
        try:
            result=run_task(preview.node,scene,preview.model,preview.geometry,target,balance)
            attached=result['attached'];last=np.asarray(result['lifts'][-1].points[-1].positions)
            state=P.state_at(preview.initial,last,preview.jaw(balance['close']));state.attached_collision_objects=[attached]
            # CylinderIK is supplied by the same production module as Preview.
            from drop_preview import CylinderIK
            ik=CylinderIK(preview.kin,P.pose_transform(attached.object.pose))
            pickup=(ik,last,state,result,balance);planned,route=carry(pickup)
            if planned['full_preview']:
                clearance=result.get('minimum_transit_descent_clearance_mm')
                clearance=float(clearance) if clearance is not None and math.isfinite(clearance) else 0.
                kin=getattr(preview,'kin',None)
                if kin is not None:
                    upper=np.asarray(kin.high).copy();upper[1]=min(upper[1],math.radians(42.))
                    margin=float(np.min(np.minimum(q-kin.low,upper-q)))
                else:margin=0.
                transit=result.get('transit');points=getattr(transit,'points',[])
                travel=sum(float(np.linalg.norm(np.asarray(b.positions)-np.asarray(a.positions))) for a,b in zip(points,points[1:]))
                score=(clearance,margin,-travel)
                if best is None or score>best[0]:best=(score,pickup,planned,route)
            else:
                rejection=f'{prefix} carry: '+planned.get('reason','unknown');reasons.append(rejection)
        except PlanningExhausted:
            if best is not None:break
            raise
        except c.Rejected as e:
            rejection=f'{prefix} pickup: {e}';reasons.append(rejection)
        finally:P.replay=original
        if directory and rejection:
            with (directory/'rejections.jsonl').open('a') as stream:
                stream.write(json.dumps({'candidate':examined,'reason':rejection})+'\n');stream.flush();os.fsync(stream.fileno())
        if examined>=max_candidates:break
    if best is not None:
        if prepared is not None:
            prepared['path'] = best[3][0]
        wall = time.monotonic()-start
        return best[1],best[2],{'mode':mode,'examined':examined,'fallback':True,'score':best[0],
                                'wall_s':wall,'pickup_wall_s':wall-carry_wall,'release_preview_wall_s':carry_wall}
    raise PlanningExhausted(f'No valid pickup and carry in {examined} distinct candidates: '+' | '.join(reasons))
