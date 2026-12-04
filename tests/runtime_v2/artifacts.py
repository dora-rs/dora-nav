"""Bounded, append-only evidence. Missing observations never become zero drops."""
import json
from pathlib import Path


def redact(value):
    if isinstance(value,dict):
        return {k:('[redacted]' if str(k).lower() in {'token','nav_token','client_token','password','secret','credential'} or str(k).lower()=='authorization' and isinstance(v,str) else redact(v)) for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [redact(v) for v in value]
    return value


class ArtifactWriter:
    def __init__(self,directory,max_bytes=16*1024*1024):
        self.directory=Path(directory);self.directory.mkdir(parents=True,exist_ok=True)
        self.limit=max_bytes;self.used=0;self.errors=[];self.closed=False
        self.stream=(self.directory/'events.jsonl').open('x')

    def record(self,event):
        if self.closed:raise ValueError('artifact finalized')
        line=json.dumps(redact(event),sort_keys=True,allow_nan=False)+'\n'
        size=len(line.encode())
        if self.used+size>self.limit:
            if not self.errors:self.errors.append('trace capacity exceeded; evidence incomplete')
            return False
        self.stream.write(line);self.stream.flush();self.used+=size
        return True

    def finalize(self,results):
        self.stream.close();self.closed=True
        results=redact(dict(results))
        if self.errors:results['passed']=False
        data=dict(schema='p4a-artifact/1',complete=not self.errors,errors=self.errors,results=results)
        path=self.directory/'manifest.json'
        with path.open('x') as out:json.dump(data,out,indent=2,allow_nan=False)
        return path
