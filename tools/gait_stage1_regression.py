"""Reproduce observer-only native tests and 0.11.25 comparisons; no hardware I/O."""
import argparse
import csv
import io
import json
import math
from pathlib import Path
import subprocess
import zipfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('output', type=Path)
parser.add_argument('--compiler', default='cc')
parser.add_argument('--recording', action='append', type=Path, default=[])
args = parser.parse_args()
root = Path(__file__).resolve().parent.parent
out = args.output.resolve()
out.mkdir(parents=True, exist_ok=True)
cc = [args.compiler] + (['cc'] if Path(args.compiler).stem == 'zig' else [])
baseline = out / 'baseline'
baseline.mkdir(exist_ok=True)
with zipfile.ZipFile(root/'firmware/0.11.25/source_snapshot.zip') as archive:
    for name in ['main/gait_estimator.c', 'main/include/gait_estimator.h']:
        (baseline/Path(name).name).write_bytes(archive.read(name))

def build(name, sources, old=False):
    command = cc + ['-std=c11', '-Wall', '-Wextra', '-Werror', '-pedantic']
    if old:
        command += ['-DGAIT_BASELINE', '-I'+str(baseline)]
    command += ['-Itools/host_fakes', '-Imain/include'] + sources + ['-lm', '-o', str(out/name)]
    result = subprocess.run(command, cwd=root, text=True, capture_output=True)
    (out/(name+'_build.log')).write_text(result.stdout+result.stderr)
    (out/(name+'_command.json')).write_text(json.dumps(command, indent=2))
    result.check_returncode()
    return out/name

def run(exe, suffix='.log', data=None):
    result = subprocess.run([str(exe)], input=data, text=True, capture_output=True)
    (out/(exe.name+suffix)).write_text(result.stdout+result.stderr)
    result.check_returncode()
    print('PASS', exe.name)
    return result.stdout

core = 'main/gait_estimator.c'
run(build('phase9', ['tools/phase9_gait_replay.c',core,'main/exo_sensor_snapshot.c','main/exo_ble_protocol.c']))
run(build('telemetry_test', ['tools/gait_confidence_telemetry_test.c','main/exo_telemetry.c']))
run(build('phase_integration', ['tools/phase10_assist_integration_replay.c','main/exo_sensor_snapshot.c',core,
    'main/exo_assist.c','tools/host_fakes/adaptive_preview.c','main/exo_swing_pulse.c',
    'main/exo_phase_profile.c','main/exo_controller.c','main/exo_bench_peak.c',
    'main/exo_command_composer.c','main/sine_reference.c']))
comparison = {}
record_summary = []
for label, old in [('baseline', True), ('candidate', False)]:
    impl = str(baseline/'gait_estimator.c') if old else core
    text = run(build(label+'_metrics', ['tools/gait_stage1_metrics.c', impl],old), '.csv')
    comparison[label] = list(csv.DictReader(io.StringIO(text)))
    if not args.recording:
        continue
    exe = build(label+'_recording_replay', ['tools/gait_recording_replay.c',impl],old)
    for path in args.recording:
        with path.open(encoding='utf-8-sig') as file:
            rows = list(csv.DictReader(file))
        data = ''.join(','.join([str(int(float(r['timestampMs'])*1000))] +
            [r[k] or 'nan' for k in ['leftPositionDeg','leftVelocityDegS','rightPositionDeg','rightVelocityDegS']])+'\n' for r in rows)
        result = subprocess.run([str(exe)], input=data, text=True, capture_output=True, check=True)
        (out/(path.stem+'_'+label+'.csv')).write_text(result.stdout)
        values = list(csv.DictReader(io.StringIO(result.stdout)))
        record_summary.append({'record':path.name,'version':label,'samples':len(values),
            'left_phase_samples':sum(math.isfinite(float(v['left_phase'])) for v in values),
            'right_phase_samples':sum(math.isfinite(float(v['right_phase'])) for v in values),
            'mean_global_quality':sum(float(v['global_quality']) for v in values)/max(1,len(values))})
(out/'comparison.json').write_text(json.dumps(comparison,indent=2))
(out/'recording_summary.json').write_text(json.dumps(record_summary,indent=2))
print('Synthetic phase is known hip peak time; recorded samples have no independent human phase truth.')
