"""Check incremental records, failure categorization, and Wilson intervals."""
import csv,json,tempfile
from pathlib import Path
import batch_runner as r

assert r.classify('Stationary arm feedback remained stale for 10 s.')=='ABORTED'
assert r.classify('The cylinder did not settle in the correct bin.')=='FAILED'
assert r.classify('Arm exceeded 0.02 rad tracking error') is None
assert r.classify('Gripper STALL') is None
assert r.wilson(0,1)[0]==0.
with tempfile.TemporaryDirectory() as tmp:
    r.CSV=Path(tmp)/'trials.csv';r.SUMMARY=Path(tmp)/'summary.json'
    for n,outcome in enumerate(('SUCCESS','FAILED','ABORTED'),1):
        row={key:'' for key in r.FIELDS};row.update(trial=n,outcome=outcome)
        r.record(row)
        data=json.loads(r.SUMMARY.read_text())
        assert data['completed']==n and len(list(csv.DictReader(r.CSV.open())))==n
    assert (data['successful'],data['FAILED'],data['ABORTED'])==(1,1,1)
    assert data['sorting_wilson_95'][0]<1/3<data['sorting_wilson_95'][1]
print('runner: incremental CSV, summary, Wilson interval and stop classification pass')
