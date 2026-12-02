"""Production identity-aware reset, with injected scene transport for testing."""
from dataclasses import replace
import time
from scene_reconcile import wait_for

class InstanceReset:
    def __init__(self, backend, ledger, log=lambda event:None):
        self.backend=backend;self.ledger=ledger;self.log=log

    def _call(self, operation, fn, *args):
        start=time.time()
        self.log({'operation':operation,'event':'request_started','wall_unix_s':start})
        try:
            value=fn(*args)
        except BaseException as error:
            self.log({'operation':operation,'event':'request_error','wall_unix_s':time.time(),
                      'duration_s':time.time()-start,'error':str(error)})
            raise
        self.log({'operation':operation,'event':'request_finished','wall_unix_s':time.time(),
                  'duration_s':time.time()-start,'confirmed':bool(value)})
        return value

    def remove(self, name):
        state=self.ledger._load()['instances'].get(name)
        if state is None:raise RuntimeError('Unknown instance; refusing removal')
        present=wait_for(lambda:sorted(self.backend.gazebo_names()),lambda value:True,record=self.log)
        if name in present:
            if state['state']=='retired':raise RuntimeError('Retired instance unexpectedly present')
            self.ledger.update(name,state='retired',unresolved_remove=True)
            confirmed=self._call("gazebo_remove",self.backend.remove,name)
            self.log({'operation':'remove','identity':name,'confirmed':confirmed})
            wait_for(lambda:sorted(self.backend.gazebo_names()),lambda names:name not in names,record=self.log)
            self.ledger.update(name,unresolved_remove=not confirmed)
        elif state['state']!='retired':
            self.ledger.update(name,state='retired',unresolved_remove=True)
        self._call("moveit_remove",self.backend.remove_moveit,name)
        wait_for(lambda:sorted(self.backend.moveit_names()),lambda names:name not in names,record=self.log)
        wait_for(lambda:sorted(self.backend.gazebo_names()),lambda names:name not in names,record=self.log)

    def spawn(self, spec, sample):
        gazebo=wait_for(lambda:sorted(self.backend.gazebo_names()),lambda value:True,record=self.log)
        if any(n.startswith('sorting_cylinder') for n in gazebo):
            raise RuntimeError('Unexpected cylinder in Gazebo before spawn')
        if any(n.startswith('sorting_cylinder') for n in self.backend.moveit_names()):
            raise RuntimeError('Unexpected cylinder in MoveIt before spawn')
        name=self.ledger.reserve(sample)
        spec=replace(spec,name=name)
        self.ledger.update(name,state='spawn_pending')
        confirmed=self._call("gazebo_spawn",self.backend.spawn,spec)
        self.log({'operation':'spawn','identity':name,'confirmed':confirmed})
        wait_for(lambda:sorted(self.backend.gazebo_names()),lambda names:name in names,record=self.log)
        observations=[]
        def read_observed():
            value=self.backend.verify_gazebo(spec)
            observations[:]=[value]
            return value is not None
        wait_for(read_observed,lambda value:value is True,record=self.log)
        observed=observations[0]
        moveit_confirmed=self._call("moveit_add",self.backend.add_moveit,spec,observed)
        self.log({'operation':'moveit_add','identity':name,'confirmed':moveit_confirmed})
        def verified():
            self.backend.verify_moveit(spec,observed)
            return True
        wait_for(verified,lambda value:value is True,record=self.log)
        names=wait_for(lambda:sorted(self.backend.gazebo_names()),lambda value:True,record=self.log)
        if {n for n in names if n.startswith('sorting_cylinder')}!={name}:
            raise RuntimeError('Unexpected cylinder identities after spawn')
        self.ledger.update(name,state='active',unresolved_spawn=not confirmed)
        if not confirmed or not moveit_confirmed:
            raise RuntimeError('Spawn or MoveIt add was unconfirmed despite readback; hold until outstanding request is reconciled')
        return name

    def reset(self, current, next_spec, sample):
        self.remove(current)
        return self.spawn(next_spec,sample)
