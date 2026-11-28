"""Native velocity telemetry tests using an explicit static-noise fixture; no device access."""
import argparse,csv,json,subprocess
from pathlib import Path
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('output',type=Path);p.add_argument('recording',type=Path);p.add_argument('--compiler',default='cc');a=p.parse_args()
a.output.mkdir(parents=True,exist_ok=True)
rows=list(csv.DictReader(a.recording.open(encoding='utf-8-sig')))
fixture=a.output/'recorded-static-noise.csv'
fixture.write_text(''.join(','.join(row[k] for k in ['leftPositionDeg','rightPositionDeg','leftVelocityDegS','rightVelocityDegS'])+'\n' for row in rows))
cc=[a.compiler]+(['cc'] if Path(a.compiler).stem=='zig' else [])
exe=a.output/'velocity_telemetry'
cmd=cc+['-std=c11','-O2','-Wall','-Wextra','-Werror','-Itools/host_fakes','-Imain/include',
 'tools/velocity_telemetry_test.c','main/exo_sensor_snapshot.c','main/exo_telemetry.c','-lm','-o',str(exe)]
(a.output/'command.json').write_text(json.dumps(cmd,indent=2)+'\n')
for stage,command in [('build',cmd),('run',[str(exe.resolve()),str(fixture.resolve())])]:
 r=subprocess.run(command,capture_output=True,text=True);(a.output/(stage+'.log')).write_text(r.stdout+r.stderr)
 print(r.stdout+r.stderr,end='');r.check_returncode()
