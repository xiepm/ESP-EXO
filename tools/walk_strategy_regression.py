"""Reproduce both 2026-11-22 strategy defects against frozen 0.11.33, then verify fixes."""
import argparse
import json
from pathlib import Path
import subprocess
import zipfile

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('output', type=Path)
p.add_argument('--compiler', default='cc')
a = p.parse_args()
root = Path(__file__).resolve().parent.parent
out = a.output.resolve(); out.mkdir(parents=True, exist_ok=True)
baseline = out/'baseline33'
with zipfile.ZipFile(root/'firmware/0.11.33/source_snapshot.zip') as z:
    for name in z.namelist():
        if name.startswith('main/') and not name.endswith('/'):
            dest = baseline/name; dest.parent.mkdir(parents=True, exist_ok=True)
            dest.write_bytes(z.read(name))
cc = [a.compiler] + (['cc'] if Path(a.compiler).stem == 'zig' else [])
cases = {
    'gait_recovery': ('gait_reversal_recovery_test', ['gait_estimator.c']),
    'direction_reversal': ('adaptive_reversal_test', ['exo_adaptive.c', 'exo_afo.c',
        'exo_adaptive_event.c', 'exo_adaptive_profile.c', 'exo_adaptive_config.c', 'exo_adaptive_safety.c']),
}
summary = {}
for label, sources_root in [('before', baseline), ('after', root)]:
    for name, (test, sources) in cases.items():
        stem = label+'_'+name; exe = out/stem
        cmd = cc + ['-std=c11','-O2','-Wall','-Wextra','-Werror','-pedantic',
                    '-I'+str(sources_root/'main/include'), '-I'+str(root/'tools/host_fakes'),
                    str(root/'tools'/(test+'.c'))] + [str(sources_root/'main'/s) for s in sources]
        cmd += ['-lm','-o',str(exe)]
        (out/(stem+'_command.json')).write_text(json.dumps(cmd,indent=2))
        built = subprocess.run(cmd,capture_output=True,text=True, cwd=root)
        (out/(stem+'_build.log')).write_text(built.stdout+built.stderr); built.check_returncode()
        run = subprocess.run([str(exe)],capture_output=True,text=True)
        (out/(stem+'.log')).write_text(run.stdout+run.stderr)
        assert run.returncode == (1 if label == 'before' else 0), run.stdout+run.stderr
        summary[stem] = dict(returncode=run.returncode, output=run.stdout+run.stderr)
        print('PASS',stem,'expected failure reproduced' if label=='before' else 'fixed')
(out/'summary.json').write_text(json.dumps(summary,indent=2))
