#!/usr/bin/env python3
"""Explicit P4A modes; preflight is passive and cannot start a graph."""
import argparse
from dataclasses import asdict
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tests'))
from runtime_v2 import isolation
from runtime_v2.artifacts import ArtifactWriter

PATH_ENV={'DORA_NAV_ROOT':'nav_root','DORA_SDK_ROOT':'sdk_root','DORA_HUNTER_ROOT':'hunter_root',
          'DORA_SDK_PYTHON':'sdk_python','DORA_NODE_PYTHON':'node_python','DORA_HUNTER_PYTHON':'hunter_python','DORA_SDK_CLI':'dora_cli'}


def paths_from_env():
    paths={}
    for env,key in PATH_ENV.items():
        value=os.environ.get(env)
        if not value or not Path(value).is_absolute():raise isolation.PreconditionFailed('explicit absolute '+env+' required')
        paths[key]=Path(value)
    return paths


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode',required=True,choices=('offline','preflight','runtime'))
    parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--config',type=Path,default=ROOT/'tests/runtime_v2/fixtures/p4a-v1.json')
    args=parser.parse_args(argv)
    writer=ArtifactWriter(args.output)
    base=dict(hardware_used=False,dora_runtime_started=False,mode=args.mode,passed=False)
    try:
        paths=paths_from_env()
        if args.mode=='offline':
            tests=sorted(str(p) for p in (ROOT/'tests/runtime_v2').glob('test_*offline.py'))
            if not tests:raise isolation.PreconditionFailed('offline suite unavailable')
            # Every file here forbids actual graph/device entrypoints.
            result=subprocess.run([str(paths['node_python']),'-m','pytest','-q',*tests],cwd=ROOT)
            writer.finalize(dict(base,passed=result.returncode==0,exit_code=result.returncode))
            return 0 if result.returncode==0 else 1
        config=json.loads(args.config.read_text())
        check=isolation.preflight(paths,config,isolation.inspect_host())
        writer.record(dict(kind='preflight',result=asdict(check),config_sha256=isolation.sha256(args.config),config=config,paths={k:str(v) for k,v in paths.items()}))
        if args.mode=='preflight' or not check.allowed:
            writer.finalize(dict(base,allowed=check.allowed,reasons=check.reasons,passed=check.allowed))
            return 0 if check.allowed else 2
        # Runtime orchestration is supplied by the later graph/client tasks.
        from runtime_v2.run import run_runtime
        return run_runtime(paths,config,args.output,writer)
    except (OSError,ValueError,ImportError,isolation.PreconditionFailed) as e:
        writer.record(dict(kind='precondition_failed',reason=str(e)))
        writer.finalize(dict(base,allowed=False,reasons=[str(e)]))
        return 2


if __name__=='__main__':raise SystemExit(main())
