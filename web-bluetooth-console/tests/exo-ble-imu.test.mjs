import test from 'node:test';
import assert from 'node:assert/strict';
import {readBleImuCycle,attitudePollDelay,validateBleImuReadings,usableBleImu,bleImuWindow,bleImuPaths} from '../lib/exo-ble-imu.ts';
import {TelemetryStreamAccumulator,telemetrySamplesToCsv,telemetrySamplesToJsonl} from '../lib/exo-telemetry-stream.ts';
import {parseRecordingPlayback} from '../lib/exo-recording-playback.ts';
import {WalkRecorder} from '../lib/exo-walk-recording.ts';
const reading=(t,page=1,extra={})=>({schema:1,page,requestStartedMs:t,receivedMs:t+20,ageMs:5,valid:true,configured:true,values:[1,2,3],...(page===0?{gyroCalibrated:true,magFused:false}:{}),...extra});
const packet=(extra={})=>({streamSequence:1,sampleSequence:1,timestampMs:1000,channel:1,leftValue:10,rightValue:20,outputAllowed:false,realOutputEnabled:false,systemState:1,droppedSincePrevious:false,activationEpochLow16:0,...extra});
test('BLE cycle reads only attitude and discards responses after cancellation',async()=>{
 let alive=true,t=1000;const calls=[],rows=[];
 await readBleImuCycle(async page=>{calls.push(page);return {...reading(1000,page),page};},()=>alive,r=>{rows.push(r);if(rows.length===2)alive=false;},()=>t+=20);
 assert.deepEqual(calls,[0]);assert.equal(rows.length,1);assert.equal(rows[0].receivedMs-rows[0].requestStartedMs,20);
 alive=false;await readBleImuCycle(async()=>{throw Error('must not read');},()=>alive,()=>{throw Error('must not accept');});
 alive=true;await readBleImuCycle(async()=>{alive=false;return reading(1000,0);},()=>alive,()=>{throw Error('must not accept cancelled response');});
 await assert.rejects(readBleImuCycle(async()=>({...reading(1000),page:2}),()=>true,()=>{}),/页/);
});
test('invalid age, slow responses and wall clock reversals cannot become valid plot points',()=>{
 assert.equal(usableBleImu(reading(1000)),true);
 assert.equal(usableBleImu(reading(1000,1,{receivedMs:1700})),false);
 assert.equal(usableBleImu(reading(1000,1,{ageMs:65535,valid:false})),false);
 for(const r of [reading(1000,1,{values:[NaN,0,0]}),reading(1000,1,{ageMs:250}),reading(1000,1,{receivedMs:999}),reading(1000,1,{page:4})])assert.throws(()=>validateBleImuReadings([r]));
});
test('IMU annotations preserve all primary values, survive later channel updates and do not attach after a reset or stale stream',()=>{
 const a=new TelemetryStreamAccumulator();assert.equal(a.acceptImuReading(reading(Date.now())),null);
 const base=a.accept(packet()).sample,t=Date.parse(base.receivedIsoTime);
 const updated=a.acceptImuReading(reading(t));assert.equal(updated.isNewSample,false);
 const {imuReadings,...main}=updated.sample;assert.deepEqual(main,base);
 assert.equal(a.acceptImuReading(reading(t)),null);
 const later=a.accept(packet({channel:2,leftValue:30,rightValue:40})).sample;
 assert.deepEqual(later.imuReadings,imuReadings);assert.equal(later.leftPositionDeg,10);
 assert.equal(a.acceptImuReading(reading(t+2000)),null);a.reset();assert.equal(a.acceptImuReading(reading(t)),null);
});
test('same recording and CSV/JSONL replay preserve independent read times, invalid flags and XYZ without filling old files',async()=>{
 const a=new TelemetryStreamAccumulator(),base=a.accept(packet()).sample,t=Date.parse(base.receivedIsoTime),r=new WalkRecorder('imu',{},async()=>{});
 r.accept(base);const updated=a.acceptImuReading(reading(t,2,{valid:false})).sample;r.accept(updated);await r.flush();
 assert.equal(r.samples().length,1);
 for(const text of [telemetrySamplesToCsv(r.samples()),telemetrySamplesToJsonl(r.samples())])assert.deepEqual(parseRecordingPlayback(text,'test').segments[0].samples[0].imuReadings,updated.imuReadings);
 assert.equal(parseRecordingPlayback(telemetrySamplesToJsonl([base]),'old').segments[0].samples[0].imuReadings,undefined);
});
test('plot segments break on invalid reads, time gaps and BLE reconnect, and never duplicate reads',()=>{
 const row=(t,session=1,valid=true)=>({webSession:session,streamSequence:1,receivedIsoTime:new Date(t).toISOString(),imuReadings:[reading(t,1,{valid})]});
 const rows=[row(1000),row(1500),row(2000,1,false),row(2500),row(5000),row(5500,2)];
 const points=bleImuWindow([...rows,rows.at(-1)],1,10);assert.equal(points.length,6);
 const paths=bleImuPaths(points,0,10,[-2,2]);assert.equal(paths.length,4);assert.equal(paths.filter(p=>p.includes('L')).length,1);
});

test('attitude snapshots require calibration flags, preserve recording/replay and keep old raw records empty',()=>{
 const a=new TelemetryStreamAccumulator(),base=a.accept(packet()).sample,t=Date.parse(base.receivedIsoTime);
 const r=reading(t,0,{values:[30,-20,60],magFused:true});
 const updated=a.acceptImuReading(r).sample;
 for(const file of [telemetrySamplesToCsv([updated]),telemetrySamplesToJsonl([updated])]){
  const row=parseRecordingPlayback(file,'attitude').segments[0].samples[0];
  assert.deepEqual(row.imuReadings,[r]);assert.equal(bleImuWindow([row],0,10)[0].valid,true);
 }
 const {gyroCalibrated,...missing}=r;assert.throws(()=>validateBleImuReadings([missing]));
 assert.throws(()=>validateBleImuReadings([reading(t,0,{values:[0,100,0]})]));
 assert.equal(usableBleImu(reading(t,0,{gyroCalibrated:false})),false);
 assert.equal(bleImuWindow([base],0,10).length,0);
});
test('attitude wraps break lines but magnetic correction flags do not; Euler pole hides roll/yaw',()=>{
 const row=(t,values,extra={})=>({webSession:1,streamSequence:1,receivedIsoTime:new Date(t).toISOString(),imuReadings:[reading(t,0,{values,...extra})]});
 const points=bleImuWindow([row(1000,[0,0,179]),row(1500,[0,0,-179]),row(2000,[0,0,-178],{magFused:true})],0,10);
 assert.equal(bleImuPaths(points,2,10,[-180,180]).length,2);
 const pole=bleImuWindow([row(1000,[10,90,20])],0,10);
 assert.equal(bleImuPaths(pole,0,10,[-180,180]).length,0);
 assert.equal(bleImuPaths(pole,1,10,[-180,180]).length,1);
 assert.equal(bleImuPaths(pole,2,10,[-180,180]).length,0);
});
test('complete BLE cycle reads firmware Euler directly, no host integration or sensor writes',async()=>{
 const calls=[],reads=[];let t=1000;
 await readBleImuCycle(async page=>{calls.push(page);return reading(t,page,{values:page===0?[30,-20,60]:[1,2,3]});},()=>true,r=>reads.push(r),()=>t+=10);
 assert.deepEqual(calls,[0]);assert.deepEqual(reads[0].values,[30,-20,60]);assert.equal(reads[0].gyroCalibrated,true);
});

test('attitude cadence targets 8Hz without bursts or catching up slow requests',()=>{
 assert.equal(attitudePollDelay(0),125);
 assert.equal(attitudePollDelay(55),70);
 assert.equal(attitudePollDelay(85),50);
 assert.equal(attitudePollDelay(300),50);
 assert.equal(attitudePollDelay(2000),50);
});
