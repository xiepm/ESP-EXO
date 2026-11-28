"""0.11.32 diagnostic protocol tests and torque equivalence to frozen 0.11.31; no hardware I/O."""
import argparse, csv, hashlib, json, subprocess, zipfile
from pathlib import Path

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('output', type=Path)
p.add_argument('--compiler', default='cc')
a = p.parse_args()
out = a.output.resolve()
out.mkdir(parents=True, exist_ok=True)
cc = [a.compiler] + (['cc'] if Path(a.compiler).stem == 'zig' else [])
flags = ['-std=c11', '-O2', '-Wall', '-Wextra', '-Werror', '-Itools/host_fakes']

def run(name, sources, root=Path('.'), args=()):
    cmd = cc + flags + ['-I'+str(root/'main/include')] + sources + ['-lm', '-o', str(out/name)]
    (out/(name+'-command.json')).write_text(json.dumps(cmd, indent=2))
    r = subprocess.run(cmd, text=True, capture_output=True)
    (out/(name+'-build.log')).write_text(r.stdout+r.stderr)
    r.check_returncode()
    r = subprocess.run([str(out/name), *map(str, args)], text=True, capture_output=True)
    (out/(name+'.log')).write_text(r.stdout+r.stderr)
    r.check_returncode()
    print('PASS', name, flush=True)
    return r.stdout

fixture = out/'c-fixture.json'
run('diagnostic-unit', ['tools/assist_diagnostic_test.c', 'main/exo_assist_diagnostic.c',
    'main/exo_telemetry.c', 'main/exo_ble_protocol.c'], args=[fixture])
assert json.loads(fixture.read_text()) == json.loads(Path('web-bluetooth-console/tests/fixtures/assist-diagnostic-0.11.31.json').read_text())
base = out/'baseline31'
with zipfile.ZipFile('firmware/0.11.31/source_snapshot.zip') as z:
    for name in z.namelist():
        if name.startswith('main/'):
            target=base/name
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(z.read(name))
sources = 'exo_adaptive.c exo_afo.c exo_adaptive_event.c exo_adaptive_profile.c exo_adaptive_config.c exo_adaptive_safety.c gait_estimator.c'.split()
results = []
for label, root in [('before31', base), ('after32', Path('.'))]:
    results.append(run(label, ['tools/assist_chain_compare.c']+[str(root/'main'/f) for f in sources], root))
assert results[0] == results[1], 'diagnostic instrumentation changed synthetic control output'
rows = list(csv.DictReader(results[1].splitlines()))
summary = {'identical': True, 'control_ticks': len(rows), 'scenarios': sorted(set(r['scenario'] for r in rows)),
    'csv_sha256': hashlib.sha256(results[1].encode()).hexdigest(),
    'scope': 'Identical synthetic 100 Hz inputs to frozen 0.11.31 and candidate. No hardware timing, radio or on-body validation.'}
(out/'torque-equivalence.json').write_text(json.dumps(summary, indent=2)+'\n')
print(json.dumps(summary, indent=2))
