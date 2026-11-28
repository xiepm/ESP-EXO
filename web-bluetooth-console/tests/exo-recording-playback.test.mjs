import test from 'node:test';
import assert from 'node:assert/strict';
import {buildRecordingPlayback, parseRecordingPlayback, playbackWindow, playbackStep} from '../lib/exo-recording-playback.ts';
import {recordingText} from '../lib/exo-walk-recording.ts';
import {telemetrySamplesToCsv, telemetrySamplesToJsonl} from '../lib/exo-telemetry-stream.ts';
import {scopePaths, SCOPE_CHANNELS} from '../lib/exo-scope.ts';

const sample=(n,extra={})=>({webSession:1,streamSequence:2,sampleSequence:n,timestampMs:n*100,
 receivedIsoTime:new Date(Date.UTC(2026,10,19)+n*100).toISOString(),receivedChannelMask:67,outputAllowed:false,
 realOutputEnabled:false,systemState:1,droppedSincePrevious:false,activationEpochLow16:0,
 leftPositionDeg:12+n,rightPositionDeg:null,leftVelocityDegS:1,rightVelocityDegS:2,
 leftMotorTorqueNm:null,rightMotorTorqueNm:null,leftPhasePercent:null,rightPhasePercent:null,
 leftAssistSuggestionNm:null,rightAssistSuggestionNm:null,leftConfidencePercent:null,
 rightConfidencePercent:null,leftAppliedTorqueNm:0,rightAppliedTorqueNm:0,...extra});
const meta={id:'fixture',schema:2,startedAt:'2026-11-19T00:00:00.000Z',endedAt:null,endReason:null,count:3,context:{},events:[]};
const samples=[sample(1),sample(2),sample(3)];

test('complete JSONL and both CSV/JSONL telemetry exports preserve original measured values, nulls and zero',()=>{
 for(const text of [recordingText(meta,samples,'jsonl'), '\ufeff'+recordingText(meta,samples,'csv'),
   telemetrySamplesToCsv(samples),telemetrySamplesToJsonl(samples)]) {
   const result=parseRecordingPlayback(text,'record');
   assert.equal(result.sampleCount,3);assert.equal(result.segments.length,1);
   assert.deepEqual(result.segments[0].samples,samples);
   assert.deepEqual(result.segments[0].times,[0,.1,.2]);
   assert.equal(result.segments[0].rateHz,10);
 }
});
test('CSV escaping accepts quoted commas, double quotes and newlines in context without corrupting samples',()=>{
 const text=recordingText({...meta,context:{assistConfig:{strategyName:'test, "quoted"\nline'}}},samples,'csv');
 assert.deepEqual(parseRecordingPlayback(text,'quoted.csv').segments[0].samples,samples);
});
test('legacy schema 1, USB rows and human markers coexist without treating USB as BLE samples',()=>{
 const events=[{type:'wearer_motion_marker',hostTime:sample(2).receivedIsoTime,value:{state:'legs_still'}},
   {type:'wearer_motion_marker',hostTime:'2026-11-19T00:01:00Z',value:{state:'moving'}}];
 const text=recordingText({...meta,schema:1,events},samples,'jsonl',[{type:'usb_trace',data:{},hostTime:sample(2).receivedIsoTime}]);
 const result=parseRecordingPlayback(text,'legacy');
 assert.equal(result.sampleCount,3);assert.equal(result.diagnosticCount,1);
 assert.deepEqual(result.segments[0].markers,[{seconds:.1,hostTime:sample(2).receivedIsoTime,label:'双腿已停住'}]);
 assert.match(result.warnings[0],/仅回放蓝牙/);
});
test('normal uint32 timestamp and sequence wrap stay continuous; stream/reboot changes split',()=>{
 const points=[sample(0xffffffff,{timestampMs:0xfffffff0}),sample(0,{timestampMs:84}),
   sample(1,{timestampMs:184}),sample(2,{timestampMs:284,streamSequence:3}),
   sample(0,{timestampMs:20,streamSequence:3}),sample(1,{timestampMs:120,streamSequence:3,webSession:2})];
 const result=buildRecordingPlayback('wrap',points);
 assert.equal(result.segments.length,4);
 assert.deepEqual(result.segments[0].times,[0,.1,.2]);
 assert.deepEqual(result.segments.map(s=>s.samples.length),[3,1,1,1]);
});
test('duplicate channel snapshots merge, including explicit invalidation; inputs remain unchanged',()=>{
 const one=sample(1,{receivedChannelMask:1}),two=sample(1,{receivedChannelMask:2,leftVelocityDegS:20}),
   invalid=sample(1,{receivedChannelMask:1,leftPositionDeg:null});
 const before=structuredClone([one,two,invalid]);
 const result=buildRecordingPlayback('duplicate',[one,two,invalid]);
 assert.equal(result.sampleCount,1);assert.equal(result.segments[0].channelMask,3);
 assert.equal(result.segments[0].samples[0].leftPositionDeg,null);
 assert.equal(result.segments[0].samples[0].leftVelocityDegS,20);
 assert.equal(result.segments[0].samples[0].leftAppliedTorqueNm,null);
 assert.deepEqual([one,two,invalid],before);
});
test('timeline window follows playhead, never exposes future samples or fills a gap',()=>{
 const segment=buildRecordingPlayback('gaps',[sample(0),sample(1),sample(20),sample(21,{droppedSincePrevious:true})]).segments[0];
 const mid=playbackWindow(segment,1,.5);assert.deepEqual(mid,[]);
 const before=playbackWindow(segment,.15,10);assert.equal(before.length,2);
 assert.ok(Math.abs(before[1].seconds+.05)<1e-9);
 const all=playbackWindow(segment,2.1,10);
 // The 1.9 s / sequence gap breaks; auxiliary loss on consecutive samples does not.
 assert.equal(scopePaths(all,SCOPE_CHANNELS[0],'left',10,[-30,60],10).length,2);
 assert.equal(playbackStep(segment,.15,-1),.1);assert.equal(playbackStep(segment,.15,1),2);
 assert.equal(playbackStep(segment,0,-1),0);assert.equal(playbackStep(segment,2.1,1),2.1);
});
test('bad files fail clearly instead of fabricating plausible data',()=>{
 for(const [text,message] of [
   ['',/文件为空/], ['type,hostTime,rawLine\nusb_trace,now,line',/不是遥测 CSV/],
   ['{"type":"sample"',/第 1 行无法解析/],
   [JSON.stringify({...samples[0],timestampMs:'NaN'}),/timestampMs/],
   [JSON.stringify({...samples[0],leftPositionDeg:'not a number'}),/leftPositionDeg/],
   [JSON.stringify({...samples[0],outputAllowed:'no'}),/outputAllowed/],
   [JSON.stringify({...samples[0],receivedChannelMask:512}),/通道/],
   [JSON.stringify({type:'session',schema:3}),/不支持此记录版本/],
   [JSON.stringify({type:'usb_trace'}),/没有可回放/],
   [recordingText(meta,[],'jsonl')+recordingText(meta,samples,'jsonl'),/多个记录头/],
   ['timestampMs,sampleSequence,receivedChannelMask\n0,1',/列数不匹配/],
   ['timestampMs,sampleSequence,receivedChannelMask\n"0,1,1',/引号未闭合/],
 ]) assert.throws(()=>parseRecordingPlayback(text,'invalid'),message);
});
test('bounded long recording seeks to end without using the live chart buffer',()=>{
 const rows=Array.from({length:72000},(_,n)=>sample(n));
 const result=buildRecordingPlayback('long',rows),segment=result.segments[0];
 assert.equal(result.sampleCount,72000);
 assert.equal(playbackWindow(segment,segment.duration,10).at(-1).sample.sampleSequence,71999);
 assert.throws(()=>buildRecordingPlayback('too long',[...rows,sample(72000)]),/72000/);
});

test('legacy gait JSON replays with host timing and preserves unmeasured channels', async()=>{
 const {createGaitRecord,appendGaitPoint}=await import('../lib/exo-gait-history.ts');
 let record=createGaitRecord('legacy-replay','2026-11-24T01:00:00Z','0.11.38','0x00000001','observation');
 const points=[0,1,5].map((seconds,index)=>({recordId:record.id,index,receivedIso:new Date(Date.parse(record.startedIso)+seconds*1000).toISOString(),systemState:1,
  leftAngleDeg:index===1?null:seconds,rightAngleDeg:-seconds,leftVelocityDegS:2,rightVelocityDegS:null,
  leftPhasePercent:null,rightPhasePercent:20,cadenceSpm:null,confidencePercent:35,gaitValid:false,
  qualityFlags:4,leftFeedbackAgeMs:2,rightFeedbackAgeMs:3,gaitAgeMs:5,assistExecution:'DISABLED',leftAssistPercent:0,rightAssistPercent:0}));
 for(const point of points)record=appendGaitPoint(record,point);
 const data=parseRecordingPlayback(JSON.stringify({schemaVersion:1,record,points},null,2),'old.json');
 assert.equal(data.clockLabel,'主机接收时间');assert.equal(data.phaseOrigin,3);
 assert.deepEqual(data.segments[0].times,[0,1,5]);assert.equal(data.segments[0].samples[1].leftPositionDeg,null);
 assert.equal(data.segments[0].samples[0].leftAppliedTorqueNm,null);assert.equal(data.segments[0].samples[0].leftMotorTorqueNm,null);
 assert.equal(data.segments[0].channelMask,43);assert.match(data.warnings[0],/约1 Hz/);
 assert.throws(()=>parseRecordingPlayback(JSON.stringify({schemaVersion:1,record,points:[]}),'empty.json'),/没有采样点/);
});
