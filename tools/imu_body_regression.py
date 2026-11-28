"""Run batch-4 wire, calibration and recorder-on/off full-chain regressions."""
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'output/imu-batch4-20261128'
OUT.mkdir(parents=True,exist_ok=True)

def run(command,name):
    (OUT/(name+'-command.json')).write_text(json.dumps(list(map(str,command)),indent=2))
    with (OUT/(name+'.log')).open('w') as f:
        subprocess.run(list(map(str,command)),cwd=ROOT,stdout=f,stderr=subprocess.STDOUT,check=True)

if not (OUT/'regression/afo_chain_command.json').exists():
    run([sys.executable,'tools/motion_observation_regression.py',OUT/'regression'],'regression')
command=json.loads((OUT/'regression/afo_chain_command.json').read_text())
source=(ROOT/'tools/afo_observer_chain_test.c').read_text()
source=source.replace('#include "exo_observation_runtime.h"','#include "exo_observation_runtime.h"\n#include "exo_body_record.h"')
source=source.replace('#include "../main/exo_observation_runtime.c"','#include "main/exo_observation_runtime.c"')
source=source.replace('auxiliary_enabled=enabled;','auxiliary_enabled=true;')
source=source.replace('double p[2]={0,.23};','if(enabled)ASSERT_TRUE(exo_body_record_start(),"recorder start");else exo_body_record_stop();\n    double p[2]={0,.23};')
source=source.replace('exo_observation_runtime_snapshot_t snap;', '''exo_sensor_status_t imu={0};exo_attitude_status_t attitude={0};
        imu.bus_ready=true;imu.qmi.configured=imu.qmi.valid=true;
        imu.qmi.source_epoch=n<2200?1:2;imu.qmi.samples=n+1;
        imu.qmi.timestamp_us=now-1000;imu.qmi.read_begin_us=now-1100;imu.qmi.value[2]=1;
        if(n>=2000&&n<2010)imu.qmi.valid=false;
        exo_body_record_publish(&imu,&attitude,now-900);
        exo_body_record_capture(&s);
        ASSERT_TRUE(memcmp(&before,&s,sizeof s)==0,"recording leaves sensor input immutable");
        if(enabled) {
            exo_body_bounds_t b;exo_body_record_bounds(&b);exo_body_packet_t packet;
            ASSERT_TRUE(exo_body_record_after(b.session,b.latest-1,b.latest,&packet),"record current frame");
            ASSERT_TRUE(packet.word[3]==s.sequence&&(packet.word[9]&48)==48,"same-frame main and AFO joined");
        }
        exo_observation_runtime_snapshot_t snap;''')
source=source.replace('if(!enabled)ASSERT_TRUE(!aux_available&&auxiliary.allocation_failed,"allocation failure only disables auxiliary");','')
source=source.replace('PASS auxiliary=%u','PASS recorder=%u')
p=OUT/'body_chain.c';p.write_text(source)
command=[str(p) if x=='tools/afo_observer_chain_test.c' else x for x in command]
command[command.index('-o')+1]=str(OUT/'body_chain')
command+=['-I.','-Itools','-Imain','-DCONFIG_EXO_OBSERVATION_SHADOW=1','main/exo_body_record.c']
run(command,'body-chain-build');run([OUT/'body_chain'],'body-chain')
zig=command[0]
run([zig,'cc','-std=c11','-O2','-Wall','-Wextra','-Werror','-fsanitize=undefined','-fno-sanitize-recover=all','-Itools/host_fakes','-Imain/include','-Imain','main/exo_body_record.c','tools/imu_body_record_test.c','-lm','-o',OUT/'body-test'],'body-build')
run([OUT/'body-test',OUT/'fixture.log'],'body-test')
run([ROOT/'.venv/bin/python','tools/imu_body_record_test.py'],'python-tests')
run([zig,'cc','-std=c11','-Wall','-Wextra','-Werror','-Itools/board_attitude_fakes','-Imain','main/exo_attitude.c','tools/board_attitude_test.c','-lm','-o',OUT/'attitude-test'],'attitude-build')
run([OUT/'attitude-test'],'attitude-test')
print('PASS batch-4 wire, ring, Python calibration, 4000-frame chain equality, board attitude')
