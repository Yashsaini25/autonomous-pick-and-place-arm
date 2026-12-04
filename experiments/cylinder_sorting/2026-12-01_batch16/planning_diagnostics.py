"""Capture rejected private candidate states without changing collision permissions."""
import json, os, time
from collections import deque

def install(c, path, drop=None):
    original=getattr(c.Check, "_diagnostic_original", c.Check)
    class DiagnosticCheck(original):
        def __init__(self,local,**options):
            super().__init__(local,**options);self.check_index=0;self.recent_states=deque(maxlen=1024)
        def __call__(self,state):
            self.check_index+=1
            self.recent_states.append(list(state.joint_state.position))
            try:return super().__call__(state)
            except c.Rejected:
                from moveit.core.collision_detection import CollisionRequest,CollisionResult
                request=CollisionRequest();request.contacts=True;request.max_contacts=20;request.distance=True
                result=CollisionResult();self.local.check_collision(request,result)
                event={'wall_unix_s':time.time(),'check_index':self.check_index,
                       'joint_names':list(state.joint_state.name),'joint_positions':list(state.joint_state.position),
                       'distance_m':float(result.distance),'contacts':[]}
                try:
                    trace_path=path.with_name(f'{path.stem}.invalid_{time.time_ns()}.states.json')
                    trace_path.write_text(json.dumps({'joint_names':list(state.joint_state.name),
                        'first_check_index':self.check_index-len(self.recent_states)+1,
                        'last_check_index':self.check_index,'states':list(self.recent_states)})+'\n')
                    event['checked_states']=str(trace_path)
                except Exception as exc:event['state_capture_error']=repr(exc)
                # Preserve the actual stage-specific world, ACM and attachments,
                # not just the candidate's initial scene.  The state is the
                # exact rejected interpolation sample.
                try:
                    from rclpy.serialization import serialize_message
                    snapshot=self.local.planning_scene_message
                    if callable(snapshot):snapshot=snapshot()
                    snapshot.robot_state=state
                    scene_path=path.with_name(f'{path.stem}.invalid_{time.time_ns()}.scene.cdr')
                    scene_path.write_bytes(serialize_message(snapshot))
                    event['exact_scene']=str(scene_path)
                except Exception as exc:
                    event['scene_capture_error']=repr(exc)
                try:
                    for key, contacts in result.contacts.items():
                        event['contacts'].append({'bodies':list(key),'details':[str(v) for v in contacts]})
                except Exception as exc:event['contacts_error']=str(exc)
                with path.open('a') as stream:
                    stream.write(json.dumps(event,allow_nan=True)+'\n');stream.flush();os.fsync(stream.fileno())
                raise
    DiagnosticCheck._diagnostic_original=original
    c.Check=DiagnosticCheck
    if drop is not None:
        original_contact=getattr(drop.ContactCheck,'_diagnostic_original_contact',drop.ContactCheck)
        class DiagnosticContactCheck(DiagnosticCheck, original_contact):
            pass
        DiagnosticContactCheck._diagnostic_original_contact=original_contact
        drop.ContactCheck=DiagnosticContactCheck
    return original
