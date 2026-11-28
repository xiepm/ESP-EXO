import test from 'node:test';
import assert from 'node:assert/strict';
import {gaitOriginForFirmware,gaitPhaseLabel,GAIT_PHASE_REFERENCE} from '../lib/exo-gait-convention.ts';
import {GaitEstimator,GaitPhaseOrigin,decodeGaitQualityFlags,supportsAdaptiveBenchActive} from '../lib/exo-ble-protocol.ts';
import {parseRecordingPlayback,buildRecordingPlayback} from '../lib/exo-recording-playback.ts';
import {recordingText} from '../lib/exo-walk-recording.ts';
import {scopePaths,SCOPE_CHANNELS} from '../lib/exo-scope.ts';
import {createGaitRecord} from '../lib/exo-gait-history.ts';

const sample={webSession:1,streamSequence:1,sampleSequence:1,timestampMs:100,receivedIsoTime:'2026-11-22T10:00:00Z',
 receivedChannelMask:127,outputAllowed:false,realOutputEnabled:false,systemState:1,droppedSincePrevious:false,activationEpochLow16:1,
 leftPositionDeg:10,rightPositionDeg:0,leftVelocityDegS:0,rightVelocityDegS:0,leftMotorTorqueNm:0,rightMotorTorqueNm:0,
 leftPhasePercent:99,rightPhasePercent:null,leftConfidencePercent:70,rightConfidencePercent:0,
 leftAssistSuggestionNm:0,rightAssistSuggestionNm:0,leftAppliedTorqueNm:0,rightAppliedTorqueNm:0};
test('new identity is explicit, legacy and unknown coordinates stay separate',()=>{
 assert.equal(GaitPhaseOrigin.INITIAL_CONTACT_ESTIMATE,3);
 assert.equal(gaitOriginForFirmware([0,11,28]),3);
 assert.equal(gaitOriginForFirmware('0.11.27'),1);
 assert.equal(gaitOriginForFirmware('0.11.49'),0);
 assert.equal(decodeGaitQualityFlags(0x8000).contactInferred,true);
 const id={firmware:[0,11,28],capabilities:0xff7f,strategyId:5,strategyVersion:15,offBodyBench:false};
 assert.equal(supportsAdaptiveBenchActive(id),true);
 assert.equal(supportsAdaptiveBenchActive({...id,strategyVersion:14}),false);
});
test('reference boundaries and invalid values do not invent a contact measurement',()=>{
 for(const stage of GAIT_PHASE_REFERENCE)assert.equal(gaitPhaseLabel(stage.start,3),`参考：${stage.label}`);
 for(const phase of [null,undefined,NaN,100,-1])assert.equal(gaitPhaseLabel(phase,3),'等待有效相位');
 assert.match(gaitPhaseLabel(60,1),/未采用初始接触/);
});
test('CSV and JSONL playback preserve firmware coordinate and exact recorded samples',()=>{
 for(const [firmware,origin] of [[[0,11,27],1],[[0,11,28],3],[[0,11,49],0]]) {
  const meta={id:'test',schema:2,startedAt:sample.receivedIsoTime,endedAt:null,endReason:null,count:1,
   context:{info:{firmware}},events:[]};
  assert.equal(buildRecordingPlayback('saved',[sample],[],0,meta.context).phaseOrigin,origin);
  for(const format of ['csv','jsonl']) {
   const result=parseRecordingPlayback(recordingText(meta,[sample],format),'record');
   assert.equal(result.phaseOrigin,origin);
   assert.deepEqual(result.segments[0].samples,[sample]);
  }
  const history=createGaitRecord('test',sample.receivedIsoTime,firmware.join('.'),'boot','observation');
  assert.equal(history.phaseOrigin,origin===3?'INITIAL_CONTACT_ESTIMATE':origin===1?'HIP_FLEXION_PEAK':'UNKNOWN');
 }
});
test('normal wrap is segmented without masking packet loss or invalid phase',()=>{
 const channel=SCOPE_CHANNELS.find(c=>c.bit===8);
 const points=[99,2,12,null,30,40].map((v,i)=>({seconds:-.5+i*.1,sample:{...sample,sampleSequence:i+1,leftPhasePercent:v}}));
 assert.equal(scopePaths(points,channel,'left',1,[0,100],10).length,3);
 points[5].sample.sampleSequence=8;
 assert.equal(scopePaths(points,channel,'left',1,[0,100],10).length,4);
});

test('0.11.33 retains initial-contact-estimate phase origin',()=>{
 assert.equal(gaitOriginForFirmware('0.11.33'),3);
});

test('event/geometry authority records explicit hip-peak origin independent of firmware version',()=>{
 const context={info:{firmware:[0,11,38]},phaseEstimatorControl:true,gaitConvention:{origin:1}};
 const meta={id:'layer2',schema:2,startedAt:sample.receivedIsoTime,endedAt:null,endReason:null,count:1,context,events:[]};
 assert.equal(GaitEstimator.EVENT_GEOMETRY,5);
 assert.equal(buildRecordingPlayback('layer2',[sample],[],0,context).phaseOrigin,1);
 for(const format of ['csv','jsonl']) {
  const result=parseRecordingPlayback(recordingText(meta,[sample],format),'layer2');
  assert.equal(result.phaseOrigin,1);
  assert.deepEqual(result.segments[0].samples,[sample]);
 }
});
