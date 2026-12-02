import json,tempfile
from pathlib import Path
from identities import IdentityLedger,LEGACY
with tempfile.TemporaryDirectory() as tmp:
 p=Path(tmp)/'ids.json';ledger=IdentityLedger(p)
 a=ledger.reserve(6); b=IdentityLedger(p).reserve(6); c=IdentityLedger(p).reserve(7)
 assert len({a,b,c,LEGACY})==4
 data=json.loads(p.read_text());assert data['instances'][LEGACY]['unresolved_remove']
 ledger.update(a,state='retired',unresolved_remove=True)
 try:ledger.update(a,state='reserved')
 except RuntimeError:pass
 else:raise AssertionError('retired identity reused')
 assert IdentityLedger(p)._load()['instances'][a]['unresolved_remove']
 print('durable unique allocation, restart and retired-name protection: PASS')
