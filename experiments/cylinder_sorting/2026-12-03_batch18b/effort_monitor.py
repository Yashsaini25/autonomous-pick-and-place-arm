"""Arm tracking safety and reaction-wrench observations, not motor torque."""
import math

NAMES=tuple('joint_%d'%i for i in range(1,6))
CEILINGS=(1.,1.,1.,.17,.17)
MAX_AGE=1.
SUSPECT_RATIO=.95
SUSPECT_SECONDS=.2
EARLY_TRACKING=.01
STALL_COMMAND_SPEED=.02
STALL_MEASURED_SPEED=.002
STALL_SECONDS=.5

class EffortPolicy:
    def __init__(self):
        self.since=[None]*5;self.reported=[False]*5;self.stalled_since=[None]*5;self.anchors=[None]*5
    def evaluate(self, now, sample):
        if any(now-sample.get(k,0.)>MAX_AGE for k in ('joint_stamp','arm_stamp')):
            return {'stop':'stale arm or projected-wrench feedback','suspected':[],'new_observations':[]}
        fields=('position','velocity','wrench','command_position','command_velocity','tracking_error')
        for key in fields:
            x=sample.get(key,())
            if len(x)!=5 or not all(math.isfinite(v) for v in x):
                return {'stop':'invalid '+key+' feedback','suspected':[],'new_observations':[]}
        errors=list(sample['tracking_error'])
        if max(map(abs,errors))>.02:
            return {'stop':'arm tracking error exceeds 0.02 rad','suspected':[],'new_observations':[],'errors':errors}
        near=[];suspected=[];new=[];stop=None
        for i,(value,limit) in enumerate(zip(sample['wrench'],CEILINGS)):
            if abs(value)>=SUSPECT_RATIO*limit:
                if self.since[i] is None:self.since[i]=now;self.anchors[i]=sample['position'][i]
                elapsed=now-self.since[i]
                if elapsed>=SUSPECT_SECONDS:
                    item={'joint':NAMES[i],'duration_s':elapsed,'wrench':value,'ceiling':limit,
                          'tracking_error':errors[i],'position':sample['position'][i],
                          'velocity':sample['velocity'][i],'command_velocity':sample['command_velocity'][i],
                          'drift_from_near_start':sample['position'][i]-self.anchors[i]}
                    near.append(item)
                    if not self.reported[i]:new.append(item);self.reported[i]=True
                    if abs(errors[i])>EARLY_TRACKING:
                        stop='near-limit reaction with elevated tracking error';suspected.append(item)
                    stalled=abs(sample['command_velocity'][i])>STALL_COMMAND_SPEED and abs(sample['velocity'][i])<STALL_MEASURED_SPEED
                    if stalled:
                        if self.stalled_since[i] is None:self.stalled_since[i]=now
                        if now-self.stalled_since[i]>=STALL_SECONDS:
                            stop='near-limit reaction with commanded motion stalled';suspected.append(item)
                    else:self.stalled_since[i]=None
                    if abs(sample['command_velocity'][i])<.001 and abs(item['drift_from_near_start'])>EARLY_TRACKING:
                        stop='near-limit reaction with unintended stationary drift';suspected.append(item)
            else:
                self.since[i]=None;self.anchors[i]=None;self.reported[i]=False;self.stalled_since[i]=None
        return {'stop':stop,'near_reaction':near,'suspected':suspected,'new_observations':new,'errors':errors}
