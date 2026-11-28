"""Build real runtime + telemetry health tests on host; never accesses devices."""
import argparse,json,subprocess
from pathlib import Path
p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path);p.add_argument('--compiler',default='cc');a=p.parse_args()
a.output.mkdir(parents=True,exist_ok=True)
cc=[a.compiler]+(['cc'] if Path(a.compiler).stem=='zig' else [])
core='exo_adaptive.c exo_afo.c exo_adaptive_event.c exo_adaptive_profile.c exo_adaptive_config.c exo_adaptive_safety.c exo_adaptive_runtime.c exo_assist.c exo_swing_pulse.c exo_phase_profile.c exo_controller.c exo_bench_peak.c exo_command_composer.c sine_reference.c exo_sensor_snapshot.c gait_estimator.c exo_control_health.c exo_telemetry.c'.split()
cmd=cc+['-std=c11','-O2','-Wall','-Wextra','-Werror','-pedantic','-Itools/host_fakes','-Itools/host_fakes/factory','-Itools/host_fakes/system','-Imain/include','-DCONFIG_EXO_ADAPTIVE_ASSIST_MODE=1','tools/control_health_test.c']+['main/'+s for s in core]+['-lm','-o',str(a.output/'control-health-test')]
(a.output/'health-command.json').write_text(json.dumps(cmd,indent=2))
for label,command in [('health-build',cmd),('health-test',[str((a.output/'control-health-test').resolve()),str(a.output/'health-fixture.json')])]:
 r=subprocess.run(command,capture_output=True,text=True);(a.output/(label+'.log')).write_text(r.stdout+r.stderr);r.check_returncode();print(r.stdout,flush=True)
assert json.loads((a.output/'health-fixture.json').read_text())==json.loads(Path('web-bluetooth-console/tests/fixtures/control-health-0.11.33.json').read_text())
print('PASS cross-language first-fault/timing fixture is unchanged')
