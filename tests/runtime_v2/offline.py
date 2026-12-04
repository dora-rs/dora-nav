"""Offline-only validation, with required skips rejected from machine-readable reports."""
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET


def jobs(paths,output):
    n,s,h=(Path(paths[k]) for k in ('nav_root','sdk_root','hunter_root'));output=Path(output)
    def pytest(label,python,tests,cwd):return label,[str(python),'-m','pytest','-q',*map(str,tests),'--junitxml='+str(output/(label+'.xml'))],cwd
    return [pytest('nav',paths['node_python'],sorted((n/'tests/runtime_v2').glob('test_*offline.py')),n),
            pytest('sdk',paths['sdk_python'],[s/'services/robot-gateway/tests/execution','--ignore='+str(s/'services/robot-gateway/tests/execution/test_nav_runtime.py'),s/'services/robot-gateway/integration/runtime_v2/test_gateway_offline.py'],s),
            pytest('hunter',paths['hunter_python'],[h/'tests'],h),
            ('native',['ctest','--test-dir',str(n/'build-execution-v2'),'--output-on-failure','--output-junit',str(output/'native.xml')],n)]


def run_offline(paths,output,writer):
    output=Path(output);passed=True
    for name,argv,cwd in jobs(paths,output):
        with (output/(name+'.log')).open('x') as log:
            result=subprocess.run(argv,cwd=cwd,stdout=log,stderr=subprocess.STDOUT,timeout=600)
        try:
            root=ET.parse(output/(name+'.xml')).getroot();tests=list(root.iter('testcase'))
            skipped=sum(1 for t in tests if t.find('skipped') is not None or t.attrib.get('status') in ('notrun','disabled'))
            ok=result.returncode==0 and bool(tests) and skipped==0
        except (OSError,ET.ParseError):tests=[];skipped=None;ok=False
        passed=passed and ok;writer.record(dict(kind='offline_suite',suite=name,command=argv,returncode=result.returncode,tests=len(tests),skipped=skipped,passed=ok))
    writer.finalize(dict(passed=passed,mode='offline',hardware_used=False,dora_runtime_started=False));return 0 if passed else 1
