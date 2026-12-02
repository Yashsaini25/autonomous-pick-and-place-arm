"""Bounded reconciliation primitives; readback errors never imply absence."""
import time

class ReadbackUnavailable(RuntimeError):
    """The independent scene query failed; this is not entity absence."""


def wait_for(read, predicate, *, timeout=20., interval=.5, clock=time.monotonic,
             sleep=time.sleep, record=lambda event:None):
    start=clock(); deadline=start+timeout
    while True:
        try:
            value=read()
            matched=predicate(value)
            record({'elapsed_s':clock()-start,'matched':bool(matched),'readback':value})
            if matched:return value
        except (ReadbackUnavailable,TimeoutError) as exc:
            record({'elapsed_s':clock()-start,'error':str(exc)})
        if clock()>=deadline:
            raise RuntimeError('Independent scene readback did not confirm the requested state within 20 s')
        sleep(min(interval,max(0.,deadline-clock())))


def remove_once(read, request, entity_id, *, record=lambda event:None, **timing):
    """Send one ID-specific remove; confirm absence via independent scene reads."""
    before=read()
    if entity_id is None:
        if before is not None:raise RuntimeError('Cylinder identity unknown')
        return {'already_absent':True,'confirmed_reply':None}
    if before != entity_id:raise RuntimeError('Cylinder identity changed before removal')
    result=request(entity_id)
    record({'operation':'remove','entity_id':entity_id,'confirmed_reply':bool(result)})
    wait_for(read,lambda value:value is None,record=record,**timing)
    return {'already_absent':False,'entity_id':entity_id,'confirmed_reply':bool(result)}


def spawn_once(read, request, old_id, *, removal_terminal=False, record=lambda event:None, **timing):
    if not removal_terminal:
        raise RuntimeError('Cannot spawn while an earlier removal may still be pending')
    if read() is not None:raise RuntimeError('Cannot spawn while a cylinder is present')
    confirmed=bool(request())
    record({'operation':'spawn','confirmed_reply':confirmed})
    new_id=wait_for(read,lambda value:value is not None,record=record,**timing)
    if old_id is not None and new_id == old_id:
        raise RuntimeError('New cylinder reused removed entity ID; hold scene')
    return {'entity_id':new_id,'confirmed_reply':confirmed}


def reconcile_absent(read_gazebo, read_moveit, remove_moveit):
    """Remove a stale MoveIt object only after a successful empty-world read."""
    if read_gazebo() is not None:
        raise RuntimeError('Gazebo cylinder still present; cannot reconcile as absent')
    if read_moveit():
        if not remove_moveit():
            raise RuntimeError('MoveIt removal not confirmed; hold until outstanding request is resolved')
    if read_gazebo() is not None or read_moveit():
        raise RuntimeError('Gazebo and MoveIt are not both empty')
