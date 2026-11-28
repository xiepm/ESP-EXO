"""Batch-4 body/hip source-clock recording. No motor commands or flashing.

decode/analyze/calibrate operate offline; capture explicitly opens USB and only
changes the diagnostic recorder. Host burst times are NOT chip conversion times.
"""
from __future__ import annotations
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import re
import struct
import time
import zlib
import numpy as np

WORDS=192
FLAGS={'qmi':1,'mag':2,'attitude':4,'nine_axis_host_skew':8,'main':16,'afo':32,'new_qmi':64,'new_mag':128}

def write_json(path,obj):
    path.write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False)+'\n')

def decode(line):
    parts=line.strip().split(',')
    if len(parts)!=6 or parts[:2]!=['BODY','1']:raise ValueError('Not a BODY schema 1 frame')
    raw=bytes.fromhex(parts[4])
    if len(raw)!=WORDS*4 or zlib.crc32(raw)!=int(parts[5],16):raise ValueError('Length/CRC mismatch')
    w=struct.unpack('<192I',raw)
    if w[0]!=1 or w[1]!=int(parts[2]) or w[2]!=int(parts[3]):raise ValueError('Header identity mismatch')
    def u64(k):return str(w[k]|w[k+1]<<32) # lossless in browser/JSON consumers
    def f(k):
        n=struct.unpack_from('<f',raw,4*k)[0];return n if math.isfinite(n) else None
    def fs(k,n):return [f(k+i) for i in range(n)]
    def signed(k):return struct.unpack_from('<i',raw,4*k)[0]
    r=dict(schema=1,session=w[1],record_id=w[2],control_sequence=w[3],coordinate_epoch=w[4],
        control_us=u64(5),imu_publication_us=u64(7),flags=w[9],ring_overwrites=w[10],
        mounting='unconfirmed',clock='esp_monotonic_us',time_basis='host_read_completion',
        qmi=dict(source_us=u64(11),read_begin_us=u64(13),count=w[15],epoch=w[16],errors=w[17],
            accel_g=fs(36,3),gyro_dps=fs(39,3),raw=[signed(k) for k in range(70,76)],timeouts=w[89],overflows=w[90]),
        mag=dict(source_us=u64(18),read_begin_us=u64(20),count=w[22],epoch=w[23],errors=w[24],
            field_ut=fs(42,3),raw=[signed(k) for k in range(76,79)],timeouts=w[91],overflows=w[92]),
        attitude=dict(calibration_epoch=w[25],updates=w[26],discontinuities=w[27],flags=w[28],
            source_us=u64(29),mag_source_us=u64(31),calibration_progress=w[33],reject_mask=w[34],
            calibration_rejections=w[35],quaternion_wxyz=fs(45,4),gyro_bias_dps=fs(49,3),
            mag_offset_ut=fs(52,3),mag_scale=fs(55,3),mag_matrix=[fs(58+3*i,3) for i in range(3)],
            mag_axis=[signed(k) for k in range(67,70)],gyro_std_dps=fs(80,3),accel_std_g=fs(83,3),gravity_delta_g=f(86)),
        chip_status_flags=w[88],wire_hex=raw.hex(),crc32=parts[5].lower())
    for side,b in [('left',96),('right',144)]:
        r[side]=dict(source_us=u64(b),source_count=w[b+2],position_epoch=w[b+3],age_us=w[b+4],flags=w[b+5],
            angle_deg=f(b+6),velocity_dps=f(b+7),position_velocity_dps=f(b+8),motor_torque_nm=f(b+9),
            event_id=u64(b+10),event_us=u64(b+12),confirmation_us=u64(b+14),period_s=f(b+16),excursion_deg=f(b+17),
            time_phase=f(b+18),geometry_phase=f(b+19),internal_phase=f(b+20),final_phase=f(b+21),
            frequency_hz=f(b+22),frequency_rate_hz_s=f(b+23),main_flags=w[b+24],main_state=w[b+25],
            motion=w[b+26],inhibit_reasons=w[b+27],afo_frequency_hz=f(b+28),afo_rate_hz_s=f(b+29),
            oscillator_phase=f(b+30),afo_reference_phase=f(b+31),afo_residual_deg=f(b+32),afo_residual_rms_deg=f(b+33),
            afo_flags=w[b+34],afo_state=w[b+35],afo_generation=w[b+36],afo_reasons=w[b+37],afo_sample_us=u64(b+38),
            afo_reference_origin=w[b+40],afo_mapping_reason=w[b+41],afo_event_id=u64(b+42),
            afo_source_count=w[b+44],afo_source_epoch=w[b+45],afo_offset_cycle=f(b+46),afo_amplitude_deg=f(b+47))
    return r

def read_log(path):
    records=[];metadata=[];errors=[];seen={};boot=None;session=None
    for number,line in enumerate(path.read_text(errors='replace').splitlines(),1):
        # Other console logging is kept in original raw file, never made into samples.
        if 'ESP-ROM:' in line or 'rst:0x' in line:boot=None;session=None
        if line.startswith('BODYMETA,'):
            p=line.split(',')
            if len(p)!=12 or p[:2]!=['BODYMETA','1'] or not all(p[i].isdigit() for i in [2,5,6,7,8,9,10,11]) or p[6]!='192':
                boot=None;session=None;errors.append(dict(line=number,error='bad metadata'));continue
            session=int(p[5])
            boot=p[2];metadata.append(dict(boot_id=boot,firmware=p[3],elf_sha256=p[4],session=int(p[5]),
                words=int(p[6]),capacity=int(p[7]),enabled=p[8]=='1',oldest=int(p[9]),latest=int(p[10]),overwrites=int(p[11])))
        if not line.startswith('BODY,'):continue
        try:
            r=decode(line)
            if boot is None:raise ValueError('Missing BODYMETA boot/firmware identity')
            if session!=r['session']:raise ValueError('Session does not match BODYMETA')
            r['boot_id']=boot;key=(boot,r['session'],r['record_id'])
            if key in seen:
                if seen[key]!=r['wire_hex']:raise ValueError('Conflicting duplicate frame')
                continue
            seen[key]=r['wire_hex'];records.append(r)
        except (ValueError,OverflowError) as e:errors.append(dict(line=number,error=str(e)))
    return records,metadata,errors

def audit(records):
    groups={}
    for r in records:groups.setdefault((r['boot_id'],r['session']),[]).append(r)
    result=[]
    for key,rr in groups.items():
        gaps=[];bad_time=[];dt=[];ages=[];skews=[]
        for previous,r in zip(rr,rr[1:]):
            if r['record_id']!=previous['record_id']+1:gaps.append([previous['record_id'],r['record_id']])
            delta=int(r['control_us'])-int(previous['control_us'])
            if delta<=0:bad_time.append(r['record_id'])
            dt.append(delta)
        for r in rr:
            if r['flags']&1:ages.append(int(r['control_us'])-int(r['qmi']['source_us']))
            if r['flags']&3==3:skews.append(abs(int(r['qmi']['source_us'])-int(r['mag']['source_us'])))
        summary=lambda a:dict(min=min(a),median=float(np.median(a)),max=max(a)) if a else None
        result.append(dict(boot_id=key[0],session=key[1],frames=len(rr),id_gaps=gaps,nonmonotonic_control_ids=bad_time,
            control_dt_us=summary(dt),qmi_host_age_us=summary(ages),qmi_mag_host_skew_us=summary(skews),
            valid_coverage={k:sum(bool(r['flags']&v) for r in rr)/len(rr) for k,v in FLAGS.items()},
            source_epochs={chip:sorted({r[chip]['epoch'] for r in rr}) for chip in ['qmi','mag']},
            calibration_epochs=sorted({r['attitude']['calibration_epoch'] for r in rr}),
            chip_clock_drift='unknown: no chip conversion clock in this driver',
            mounting='not calibrated by recording'))
    return result

def flatten(obj,prefix=''):
    out={}
    for key,value in obj.items():
        name=prefix+key
        if isinstance(value,dict):out.update(flatten(value,name+'.'))
        elif isinstance(value,list):out[name]=json.dumps(value,allow_nan=False)
        else:out[name]=value
    return out

def export(path,out):
    records,meta,errors=read_log(path);out.mkdir(parents=True,exist_ok=True)
    with (out/'frames.jsonl').open('w') as f:
        for r in records:f.write(json.dumps(r,allow_nan=False)+'\n')
    if records:
        rows=[flatten(r) for r in records]
        with (out/'frames.csv').open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    write_json(out/'audit.json',dict(input_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        metadata=meta,errors=errors,sessions=audit(records)))
    return records

def calibrate(records,annotations,source_sha):
    """Fit board→body FLU rotation from labelled motion, never from a drawing.
    Stationary establishes up and gyro bias; forward tilt establishes +left
    rotation axis; independent left turn checks +up. Refuses ambiguous motion.
    """
    if len({(r['boot_id'],r['session'],r['qmi']['epoch'],r['attitude']['calibration_epoch']) for r in records})!=1:
        raise ValueError('Calibration requires one boot/session/source/calibration epoch')
    intervals=sorted((int(x['from_us']),int(x['to_us'])) for x in annotations)
    if any(b>=c for (_,b),(c,_) in zip(intervals,intervals[1:])):
        raise ValueError('Calibration annotation intervals must not overlap')
    def window(label):
        intervals=[x for x in annotations if x['label']==label]
        if len(intervals)!=1:raise ValueError('Exactly one interval required: '+label)
        a,b=map(int,(intervals[0]['from_us'],intervals[0]['to_us']))
        if b<=a:raise ValueError('Reversed annotation')
        rr=[r for r in records if a<=int(r['qmi']['source_us'])<=b]
        if not rr or any(not r['flags']&1 for r in rr):raise ValueError('Invalid IMU in '+label)
        unique={}
        for r in rr:
            old=unique.get(r['qmi']['count'])
            if old and old['qmi']!=r['qmi']:raise ValueError('Conflicting source sample identity')
            unique[r['qmi']['count']]=r
        rr=list(unique.values())
        t=np.array([int(r['qmi']['source_us']) for r in rr]);delta=np.diff(t)
        if len(rr)<30 or (delta<=0).any() or (delta>50000).any():raise ValueError('Insufficient/gapped motion window')
        if t[0]-a>50000 or b-t[-1]>50000:raise ValueError('Truncated annotation')
        accel=np.array([r['qmi']['accel_g'] for r in rr],dtype=float)
        gyro=np.array([r['qmi']['gyro_dps'] for r in rr],dtype=float)
        if accel.shape!=(len(rr),3) or gyro.shape!=(len(rr),3) or not np.isfinite(accel).all() or not np.isfinite(gyro).all():
            raise ValueError('Nonfinite or malformed calibration vectors')
        return rr,t,accel,gyro
    _,t,a,g=window('stationary_upright')
    if t[-1]-t[0]<2000000 or len(t)<100:raise ValueError('Stationary interval must span >=2 s and >=100 distinct samples')
    bias=g.mean(axis=0);up=a.mean(axis=0);norm=np.linalg.norm(up)
    if (g.std(axis=0,ddof=1)>1.5).any() or (a.std(axis=0,ddof=1)>.03).any() or not .85<=norm<=1.15:
        raise ValueError('Not stationary or inconsistent gravity magnitude')
    up/=norm
    _,_,_,forward=window('forward_tilt');rotation=forward.mean(axis=0)-bias
    lateral=rotation-up*np.dot(rotation,up)
    if np.linalg.norm(lateral)<5 or abs(np.dot(rotation,up))>.35*np.linalg.norm(rotation):
        raise ValueError('Forward tilt is too small or mixed with yaw')
    left=lateral/np.linalg.norm(lateral);front=np.cross(left,up);matrix=np.array([front,left,up])
    _,_,_,turn=window('left_turn');turn=(turn-bias)@matrix.T;mean=turn.mean(axis=0)
    if mean[2]<5 or np.linalg.norm(mean[:2])>.35*mean[2]:raise ValueError('Left turn sign/axis validation failed')
    # Single-pose data do not calibrate accelerometer scale/offset or magnetometer.
    result=dict(schema=1,kind='offline_motion_calibration_candidate',source_sha256=source_sha,
        source_identity={k:records[0][k] for k in ['boot_id','session']},source_epoch=records[0]['qmi']['epoch'],
        attitude_calibration_epoch=records[0]['attitude']['calibration_epoch'],axes='X forward, Y left, Z up; right-handed',
        board_to_body=matrix.tolist(),gyro_bias_dps=bias.tolist(),stationary_accel_norm_g=float(norm),
        validation_left_turn_mean_dps=mean.tolist(),annotations=annotations,
        accel_scale_calibrated=False,magnetometer_calibrated_by_this_tool=False,
        hardware_applied=False,note='No firmware write. Requires representative labelled physical measurements.')
    result['calibration_id']=hashlib.sha256(json.dumps(result,sort_keys=True).encode()).hexdigest()
    return result

def apply_calibration(records,calibration,source_sha):
    """Apply only to the exact reviewed recording; preserve raw data and flags."""
    import copy
    candidate=dict(calibration);identity=candidate.pop('calibration_id',None)
    if identity!=hashlib.sha256(json.dumps(candidate,sort_keys=True).encode()).hexdigest():
        raise ValueError('Calibration content hash mismatch')
    if source_sha!=calibration['source_sha256']:raise ValueError('Calibration belongs to another recording')
    matrix=np.asarray(calibration['board_to_body'],dtype=float);bias=np.asarray(calibration['gyro_bias_dps'],dtype=float)
    if matrix.shape!=(3,3) or bias.shape!=(3,) or not np.isfinite(matrix).all() or not np.isfinite(bias).all() or not np.allclose(matrix@matrix.T,np.eye(3),atol=1e-6) or not np.isclose(np.linalg.det(matrix),1):
        raise ValueError('Invalid right-handed rotation/bias')
    result=[]
    for r in records:
        if any(r[k]!=v for k,v in calibration['source_identity'].items()) or r['qmi']['epoch']!=calibration['source_epoch'] or r['attitude']['calibration_epoch']!=calibration['attitude_calibration_epoch']:
            raise ValueError('Calibration source identity changed')
        out=copy.deepcopy(r);a=np.asarray(r['qmi']['accel_g'],dtype=float);g=np.asarray(r['qmi']['gyro_dps'],dtype=float)
        valid=bool(r['flags']&1) and np.isfinite(a).all() and np.isfinite(g).all()
        out['body_derived']=dict(calibration_id=identity,valid=valid,axes='FLU',
            accel_g=(matrix@a).tolist() if valid else None,
            gyro_dps=(matrix@(g-bias)).tolist() if valid else None,
            magnetic_field_ut=None,orientation=None,
            note='Offline motion candidate; board attitude and magnetic axes retained separately')
        result.append(out)
    return result

def capture(args):
    import serial
    from serial.tools import list_ports
    devices=[p for p in list_ports.comports() if p.device==args.port and p.vid==0x303a and p.pid==0x1001]
    if len(devices)!=1:raise ValueError('Explicit ESP32 USB JTAG serial device required')
    args.output.mkdir(parents=True,exist_ok=False)
    port=serial.Serial(port=None,baudrate=115200,timeout=.05,write_timeout=2)
    port.dtr=False;port.rts=False;port.port=args.port
    raw=(args.output/'raw.log').open('wb');started=False
    def query(command,prefix,timeout=4):
        if not (command=='system_status' or re.fullmatch(r'body_record (status|start|stop|[0-9]+:[0-9]+)',command)):
            raise ValueError('Command not allowed')
        port.write((command+'\r').encode());end=time.monotonic()+timeout;lines=[]
        while time.monotonic()<end:
            line=port.readline(16384);raw.write(line);raw.flush()
            text=line.decode(errors='replace').strip();lines.append(text)
            if started and ('ESP-ROM:' in text or 'rst:0x' in text):raise RuntimeError('Device reboot during recording')
            if text.startswith('BODYERROR'):raise RuntimeError(text)
            if prefix and text.startswith(prefix):return text
        if prefix:raise TimeoutError('No supported recorder response; firmware may be older')
        return '\n'.join(lines)
    try:
        port.open()
        status=query('system_status',None)
        if not re.search(r'Output allowed:\s+no',status) or not re.search(r'Run requested:\s+no',status):
            raise RuntimeError('Expected explicit output-disabled state; no recording started')
        old=query('body_record status','BODYMETA,').split(',')
        if old[8]!='0':raise RuntimeError('Existing recording active; refusing to replace it')
        meta=query('body_record start','BODYMETA,').split(',');started=True;session=int(meta[5]);cursor=0
        end=time.monotonic()+args.seconds
        while time.monotonic()<end:
            reply=query(f'body_record {session}:{cursor}','BODYEND,').split(',')
            if int(reply[2])!=session:raise RuntimeError('Session changed')
            cursor=int(reply[3]);time.sleep(.02)
        query('body_record stop','BODYMETA,');started=False
        # Freeze and drain final bounded ring; no interpolation of overwritten IDs.
        for _ in range(3):
            reply=query(f'body_record {session}:{cursor}','BODYEND,').split(',');cursor=int(reply[3])
            if cursor>=int(reply[4]):break
        query('system_status',None)
    finally:
        if started:
            try:query('body_record stop','BODYMETA,')
            except Exception:pass
        port.close();raw.close()
        export(args.output/'raw.log',args.output)

def main():
    ap=argparse.ArgumentParser(description=__doc__);sub=ap.add_subparsers(dest='command',required=True)
    d=sub.add_parser('decode');d.add_argument('input',type=Path);d.add_argument('output',type=Path)
    c=sub.add_parser('capture');c.add_argument('--port',required=True);c.add_argument('--seconds',type=float,default=30);c.add_argument('output',type=Path)
    k=sub.add_parser('calibrate');k.add_argument('frames',type=Path);k.add_argument('annotations',type=Path);k.add_argument('output',type=Path)
    k=sub.add_parser('apply');k.add_argument('frames',type=Path);k.add_argument('calibration',type=Path);k.add_argument('output',type=Path)
    a=ap.parse_args()
    if a.command=='capture':
        if not 1<=a.seconds<=600:ap.error('Capture seconds must be 1..600')
        capture(a)
    elif a.command=='decode':export(a.input,a.output)
    else:
        records=[json.loads(line) for line in a.frames.read_text().splitlines() if line]
        source_sha=hashlib.sha256(a.frames.read_bytes()).hexdigest()
        if a.command=='calibrate':write_json(a.output,calibrate(records,json.loads(a.annotations.read_text()),source_sha))
        else:
            result=apply_calibration(records,json.loads(a.calibration.read_text()),source_sha)
            with a.output.open('w') as f:
                for row in result:f.write(json.dumps(row,allow_nan=False)+'\n')

if __name__=='__main__':main()
