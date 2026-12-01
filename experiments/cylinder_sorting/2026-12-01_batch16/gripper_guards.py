"""Tracking thresholds for gripper trajectories, independent of arm limits."""
def check(errors, actual, start, contact=False):
    for error, position, initial in zip(errors,actual,start,strict=True):
        if abs(error)>0.10 and abs(position-initial)<=0.002:
            raise RuntimeError('Gripper STALL: tracking error above 0.10 rad and joint within 0.002 rad of start.')
    limit=0.01 if contact else 0.06
    peak=max(abs(e) for e in errors)
    if peak>limit:
        raise RuntimeError(f'Gripper tracking exceeded {limit:.2f} rad ({peak:.6f} rad).')
    return peak
