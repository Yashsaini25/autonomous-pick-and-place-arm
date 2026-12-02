"""Production identity-aware reset, with injected scene transport for testing."""
from dataclasses import replace
from scene_reconcile import wait_for

class InstanceReset:
    def __init__(self, backend, ledger, log=lambda event:None):
        self.backend=backend;self.ledger=ledger;self.log=log

    def remove(self, name):
        state=self.ledger._load()['instances'].get(name)
        if state is None:raise RuntimeError('Unknown instance; refusing removal')
        present=wait_for(lambda:sorted(self.backend.gazebo_names()),lambda value:True,record=self.log)
        if name in present:
            if state['state']=='retired':raise RuntimeError('Retired instance unexpectedly present')
            self.ledger.update(name,state='retired',unresolved_remove=True)
            confirmed=self.backend.remove(name)
            self.log({'operation':'remove','identity':name,'confirmed':confirmed})
            wait_for(lambda:sorted(self.backend.gazebo_names()),lambda names:name not in names,record=self.log)
            self.ledger.update(name,unresolved_remove=not confirmed)
        elif state['state']!='retired':
            self.ledger.update(name,state='retired',unresolved_remove=True)
        self.backend.remove_moveit(name)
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
        confirmed=self.backend.spawn(spec)
        self.log({'operation':'spawn','identity':name,'confirmed':confirmed})
        wait_for(lambda:sorted(self.backend.gazebo_names()),lambda names:name in names,record=self.log)
        observed=self.backend.verify_gazebo(spec)
        moveit_confirmed=self.backend.add_moveit(spec,observed)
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
