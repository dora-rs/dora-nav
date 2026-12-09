#!/usr/bin/env python3
"""Explicit P4A/P4B/Tracer modes; preflight is passive and cannot start a graph."""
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


# The package of a package-robot profile (tests/runtime_v2/graph.py GraphRobot.package_key), required for it only.
PACKAGE_ENV={'tracer':{'DORA_TRACER_ROOT':'tracer_root'}}


def paths_from_env(profile='p4a'):
    paths={}
    for env,key in (*PATH_ENV.items(),*PACKAGE_ENV.get(profile,{}).items()):
        value=os.environ.get(env)
        if not value or not Path(value).is_absolute():raise isolation.PreconditionFailed('explicit absolute '+env+' required')
        paths[key]=Path(value)
    return paths


def parser():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode',required=True,choices=('offline','preflight','runtime'))
    parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--config',type=Path,default=ROOT/'tests/runtime_v2/fixtures/p4a-v1.json')
    # Matrix profile (design §19.8): p4a = 98 attempts on P4A doubles; p4b = 119 with real localization; tracer = 75 on the
    # P4A doubles around the Tracer Mini package's chassis node (DORA_TRACER_ROOT; tests/runtime_v2/README.md).
    parser.add_argument('--profile',choices=('p4a','p4b','tracer'),default='p4a')
    return parser


def main(argv=None):
    args=parser().parse_args(argv)
    writer=ArtifactWriter(args.output)
    base=dict(hardware_used=False,dora_runtime_started=False,mode=args.mode,profile=args.profile,passed=False)
    try:
        paths=paths_from_env(args.profile)
        if args.mode=='offline':
            from runtime_v2.offline import run_offline
            return run_offline(paths,args.output,writer)
        config=json.loads(args.config.read_text())
        check=isolation.preflight(paths,config,isolation.inspect_host())
        writer.record(dict(kind='preflight',result=asdict(check),config_sha256=isolation.sha256(args.config),config=config,paths={k:str(v) for k,v in paths.items()}))
        if args.mode=='preflight' or not check.allowed:
            writer.finalize(dict(base,allowed=check.allowed,reasons=check.reasons,passed=check.allowed))
            return 0 if check.allowed else 2
        # Runtime orchestration is supplied by the later graph/client tasks.
        from runtime_v2.run import run_runtime
        return run_runtime(paths,config,args.output,writer,profile=args.profile)
    except (OSError,ValueError,ImportError,isolation.PreconditionFailed) as e:
        writer.record(dict(kind='precondition_failed',reason=str(e)))
        writer.finalize(dict(base,allowed=False,reasons=[str(e)]))
        return 2


if __name__=='__main__':raise SystemExit(main())
