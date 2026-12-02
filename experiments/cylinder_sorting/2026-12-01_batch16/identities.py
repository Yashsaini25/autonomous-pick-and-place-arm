"""Durable cylinder instance allocation; identities are retired permanently."""
import fcntl
import json
import os
from pathlib import Path
import uuid

LEGACY='sorting_cylinder'

class IdentityLedger:
    def __init__(self,path):
        self.path=Path(path)
        self.lock_path=self.path.with_suffix(self.path.suffix+'.lock')
    def _load(self):
        if self.path.exists():
            data=json.loads(self.path.read_text())
            if data.get('version')!=1 or not isinstance(data.get('instances'),dict):
                raise RuntimeError('Invalid cylinder identity ledger')
            return data
        return {'version':1,'instances':{LEGACY:{'state':'retired','unresolved_remove':True}}}
    def reserve(self,sample):
        if not 1<=sample<=20:raise ValueError('sample must be 1–20')
        self.path.parent.mkdir(parents=True,exist_ok=True)
        with self.lock_path.open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX)
            data=self._load()
            while True:
                name=f'sorting_cylinder_20261129_{sample:03}_{uuid.uuid4().hex}'
                if name not in data['instances']:break
            data['instances'][name]={'sample':sample,'state':'reserved','unresolved_remove':False}
            self._write(data)
            return name
    def update(self,name,**changes):
        with self.lock_path.open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX);data=self._load()
            if name not in data['instances']:raise RuntimeError('Unknown cylinder identity')
            item=data['instances'][name]
            if item['state']=='retired' and changes.get('state','retired')!='retired':
                raise RuntimeError('Retired cylinder identity cannot be reused')
            item.update(changes);self._write(data)
    def _write(self,data):
        tmp=self.path.with_suffix(self.path.suffix+'.tmp')
        with tmp.open('w') as stream:
            json.dump(data,stream,indent=2);stream.write('\n');stream.flush();os.fsync(stream.fileno())
        os.replace(tmp,self.path)
        fd=os.open(self.path.parent,os.O_RDONLY|os.O_DIRECTORY)
        try:os.fsync(fd)
        finally:os.close(fd)
