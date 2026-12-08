"""Pure native CTest harness; no graph launch and no sockets."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from runtime_v2.graph import prepare_graph
N=Path(__file__).resolve().parents[2];S=Path('/home/nvidia/.codex/worktrees/123c/open-robot-stack');H=Path('/home/nvidia/nvme/dora-lab/tmp/hunter-sdk-p1')
paths=dict(nav_root=N,sdk_root=S,hunter_root=H,node_python=S/'.venv/nav311/bin/python')
with tempfile.TemporaryDirectory(prefix='p4a-routes-') as tmp:
    graph=prepare_graph(Path(tmp)/'graph',paths,dict(run_id='offline-routes',case='straight',ports=dict(execution=22101,operator=22102,websocket=22103),token='offline-only'))
    request=Path(tmp)/'request.json';request.write_text(json.dumps(dict(fixture=graph.config,planner=str(graph.yaml.parent/'gen/hybrid_astar.json'),controller=str(graph.yaml.parent/'gen/pure_pursuit.json'))))
    completed=subprocess.run([str(N/'build-execution-v2/test_runtime_routes')],env=dict(os.environ,P4A_ROUTE_REQUEST=str(request)),timeout=60)
    raise SystemExit(completed.returncode)
