"""Offline split-quality/control-chain regression against frozen 0.11.29."""
import argparse, csv, json, subprocess, zipfile
from pathlib import Path
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('output',type=Path)
p.add_argument('--compiler',default='cc')
a=p.parse_args();out=a.output.resolve();out.mkdir(parents=True,exist_ok=True)
cc=[a.compiler]+(['cc'] if Path(a.compiler).stem=='zig' else [])
flags=['-std=c11','-O2','-Wall','-Wextra','-Werror','-Itools/host_fakes']
def build_run(name,sources,extra=(),csv_output=False):
    cmd=cc+flags+list(extra)+sources+['-lm','-o',str(out/name)]
    (out/(name+'_command.json')).write_text(json.dumps(cmd,indent=2))
    r=subprocess.run(cmd,text=True,capture_output=True)
    (out/(name+'_build.log')).write_text(r.stdout+r.stderr);r.check_returncode()
    r=subprocess.run([str(out/name)],text=True,capture_output=True)
    (out/(name+('.csv' if csv_output else '.log'))).write_text(r.stdout+r.stderr);r.check_returncode()
    print('PASS',name,flush=True)
    return list(csv.DictReader(r.stdout.splitlines())) if csv_output else []
build_run('unit',['tools/assist_chain_test.c','main/exo_ble_protocol.c'],['-Imain/include'])
base=out/'baseline29'
with zipfile.ZipFile('firmware/0.11.29/source_snapshot.zip') as z:
    for name in z.namelist():
        if name.startswith('main/'):
            target=base/name;target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(z.read(name))
sources='exo_adaptive.c exo_afo.c exo_adaptive_event.c exo_adaptive_profile.c exo_adaptive_config.c exo_adaptive_safety.c gait_estimator.c'.split()
summary={}
for label,root in [('before',base),('after',Path('.'))]:
    extra=['-I'+str(root/'main/include')]+(['-DCHAIN_BASELINE'] if label=='before' else [])
    rows=build_run(label,['tools/assist_chain_compare.c']+[str(root/'main'/f) for f in sources],extra,True)
    summary[label]={}
    for scenario in ['steady','cadence_jump','tiny_motion']:
        subset=[r for r in rows if r['scenario']==scenario and 4<=float(r['t_s'])<12]
        v=[abs(float(r['left_output'])) for r in subset]
        summary[label][scenario]={'peak_nm':max(v),'mean_absolute_nm':sum(v)/len(v),
            'nonzero_fraction':sum(x>1e-6 for x in v)/len(v)}
(out/'torque-comparison.json').write_text(json.dumps(summary,indent=2))
print('Synthetic 100 Hz inputs; not human phase accuracy or on-body validation.')
