"""Offline telemetry latency and gait-boundary regression; no device access."""
import argparse,subprocess,zipfile
from pathlib import Path
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('output',type=Path);p.add_argument('--compiler',default='cc');a=p.parse_args()
a.output.mkdir(parents=True,exist_ok=True)
cc=[a.compiler]+(['cc'] if Path(a.compiler).stem=='zig' else [])
base=a.output/'before';base.mkdir(exist_ok=True)
with zipfile.ZipFile('firmware/0.11.28/source_snapshot.zip') as z:
 for f in ['main/gait_estimator.c','main/include/gait_estimator.h']:(base/Path(f).name).write_bytes(z.read(f))
cases=[('telemetry_latency',['tools/telemetry_latency_test.c','main/exo_telemetry.c','main/exo_ble_protocol.c'],[]),
       ('gait_reversal_recovery',['tools/gait_reversal_recovery_test.c','main/gait_estimator.c'],[]),
       ('gait_boundary',['tools/gait_boundary_test.c','main/gait_estimator.c'],[]),
       ('gait_boundary_before',['tools/gait_boundary_test.c',str(base/'gait_estimator.c')],['-DGAIT_BASELINE','-I'+str(base)])]
for name,sources,extra in cases:
 exe=a.output/name
 cmd=cc+['-std=c11','-O2','-Wall','-Wextra','-Werror']+extra+['-Itools/host_fakes','-Imain/include']+sources+['-lm','-o',str(exe)]
 (a.output/(name+'_command.txt')).write_text(subprocess.list2cmdline(cmd))
 for stage,command in [('build',cmd),('run',[str(exe.resolve())])]:
  result=subprocess.run(command,text=True,capture_output=True)
  (a.output/(name+'_'+stage+'.log')).write_text(result.stdout+result.stderr)
  result.check_returncode()
 print('PASS',name,flush=True)
