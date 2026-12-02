"""Capture rejected private candidate states without changing collision permissions."""
import json, os, time

def install(c, path):
    original=getattr(c.Check, "_diagnostic_original", c.Check)
    class DiagnosticCheck(original):
        def __init__(self,local):
            super().__init__(local);self.check_index=0
        def __call__(self,state):
            self.check_index+=1
            try:return super().__call__(state)
            except c.Rejected:
                from moveit.core.collision_detection import CollisionRequest,CollisionResult
                request=CollisionRequest();request.contacts=True;request.max_contacts=20;request.distance=True
                result=CollisionResult();self.local.check_collision(request,result)
                event={'wall_unix_s':time.time(),'check_index':self.check_index,
                       'joint_names':list(state.joint_state.name),'joint_positions':list(state.joint_state.position),
                       'distance_m':float(result.distance),'contacts':[]}
                try:
                    for key, contacts in result.contacts.items():
                        event['contacts'].append({'bodies':list(key),'details':[str(v) for v in contacts]})
                except Exception as exc:event['contacts_error']=str(exc)
                with path.open('a') as stream:
                    stream.write(json.dumps(event,allow_nan=True)+'\n');stream.flush();os.fsync(stream.fileno())
                raise
    DiagnosticCheck._diagnostic_original=original
    c.Check=DiagnosticCheck
    return original
