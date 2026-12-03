"""Pure, bounded policy for tentative arm projected-wrench monitoring.

Effort state is a projected transmitted wrench, not measured motor effort.
The policy does not itself cancel goals or pause a simulator.
"""
import math

NAMES=tuple('joint_%d'%i for i in range(1,6))
CEILINGS=(1.,1.,1.,.17,.17)
MAX_AGE=1.
SUSPECT_RATIO=.95
SUSPECT_SECONDS=.2

class EffortPolicy:
    def __init__(self):
        self.since=[None]*5
    def evaluate(self, now, sample):
        if any(now-sample.get(k,0.)>MAX_AGE for k in ('joint_stamp','arm_stamp')):
            return {'stop':'stale arm or projected-wrench feedback','suspected':[]}
        fields=('position','velocity','wrench','command_position','command_velocity','tracking_error')
        for key in fields:
            x=sample.get(key,())
            if len(x)!=5 or not all(math.isfinite(v) for v in x):
                return {'stop':'invalid '+key+' feedback','suspected':[]}
        errors=list(sample['tracking_error'])  # synchronized controller feedback, not separately sampled joint position
        if max(map(abs,errors))>.02:
            return {'stop':'arm tracking error exceeds 0.02 rad','suspected':[],'errors':errors}
        events=[]
        for i,(value,limit) in enumerate(zip(sample['wrench'],CEILINGS)):
            if abs(value)>=SUSPECT_RATIO*limit:
                if self.since[i] is None:self.since[i]=now
                elapsed=now-self.since[i]
                if elapsed>=SUSPECT_SECONDS:events.append({'joint':NAMES[i],'duration_s':elapsed,'wrench':value,'ceiling':limit})
            else:self.since[i]=None
        return {'stop':'sustained near-limit projected wrench' if events else None,
                'suspected':events,'errors':errors}
