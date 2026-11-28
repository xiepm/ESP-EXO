import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {parseResponse,encodeRequest,Opcode} from '../lib/exo-ble-protocol.ts';
import {assembleMotionObservation,observationRequest,observationReasons} from '../lib/exo-motion-observation.ts';
const frames=JSON.parse(readFileSync(new URL('./fixtures/motion-observation-v1.json',import.meta.url),'utf8'));
const fixture=()=>frames.map(f=>parseResponse(Uint8Array.from(f)));
test('C encoder to TS decoder: bilateral phases, independent validity, full event ID, signed cross support',()=>{
 const o=assembleMotionObservation(fixture());
 assert.equal(o.sequence,42);assert.equal(o.capturedMs,1234567);
 const [l,r]=o.side;
 assert.equal(l.phaseTime.phase,.25);assert.equal(l.phaseTime.periodMs,1100);
 assert.equal(l.phaseGeometry.phase,.75);assert.equal(l.phaseGeometry.observedMs,1234552);
 assert.equal(r.phaseTime.valid,true);assert.equal(r.phaseGeometry.phase,null);assert.equal(r.phaseGeometry.valid,false);
 assert.equal(r.phaseGeometry.ageMs,65535);assert.equal(l.event.id,BigInt('0xfedcba9876543210').toString());
 assert.equal(l.event.confirmed,true);assert.equal(l.cross.periodRatio,1.25);assert.equal(l.cross.eventSeparation,-.4);
 assert.equal(l.sourceEpoch,0x12345678);assert.equal(l.sourceCount,0xabcdef01);
 assert.deepEqual(observationReasons(l.rejectionFlags),['速度未硬件标定','电机速度不可用']);
});
test('strict read-only schema, page, token and phase consistency',()=>{
 assert.deepEqual([...encodeRequest(Opcode.GET_MOTION_OBSERVATION,9,observationRequest(0))],[1,43,9,4,1,0,0,0]);
 for(const args of [[-1,0],[15,1],[1,0],[0,1],[1,65536],[.5,0]])assert.throws(()=>observationRequest(...args));
 assert.throws(()=>encodeRequest(Opcode.GET_MOTION_OBSERVATION,9,Uint8Array.of(2,0,0,0)));
 for(const [page,offset,value] of [[0,4,2],[0,8,3],[0,10,3],[1,16,0],[1,8,65535],[1,10,10001],[3,8,2],[4,8,3],[6,8,8]]) {
  const f=Uint8Array.from(frames[page]);new DataView(f.buffer).setUint16(offset,value,true);assert.throws(()=>parseResponse(f));
 }
});
test('partial, reordered, mixed-token reads never publish',()=>{
 const p=fixture();assert.throws(()=>assembleMotionObservation(p.slice(0,14)));
 assert.throws(()=>assembleMotionObservation([p[0],p[2],p[1],...p.slice(3)]));
 assert.throws(()=>assembleMotionObservation(p.map((v,i)=>i===8?{...v,token:18}:v)));
});
test('compiled out and waiting are distinct from published invalid phases',()=>{
 for(const state of [0,1]) {
  const p=fixture()[0];p.words=[1,state,0,0,0,0];const o=assembleMotionObservation([p]);
  assert.equal(o.state,state);assert.deepEqual(o.side,[]);
  assert.throws(()=>assembleMotionObservation([p,...fixture().slice(1)]));
 }
 const bad=Uint8Array.from([1,0xab,9,4,0x22,0,1,0]);
 assert.equal(parseResponse(bad).resultName,'UNKNOWN_OPCODE');
});
import {assemblePhaseEstimates} from '../lib/exo-motion-observation.ts';
test('gait chart reads only the five phase pages and keeps A/B independently unavailable',()=>{
 const p=fixture(),selected=[0,1,2,8,9].map(i=>p[i]);
 const result=assemblePhaseEstimates(selected);
 assert.deepEqual(result.side,[{time:25,geometry:75},{time:25,geometry:null}]);
 assert.equal(result.sequence,42);
 assert.deepEqual(Object.keys(result).sort(),['capturedMs','observationSchema','sequence','side','state']);
 assert.throws(()=>assemblePhaseEstimates(selected.slice(0,4)));
 assert.throws(()=>assemblePhaseEstimates(selected.map((v,i)=>i===4?{...v,token:18}:v)));
 assert.throws(()=>assemblePhaseEstimates([selected[0],selected[2],selected[1],...selected.slice(3)]));
 for(const state of [0,1])assert.deepEqual(assemblePhaseEstimates([{...p[0],words:[1,state,0,0,0,0]}]).side,[]);
});

test('schema 2 snapshot semantics remain distinguishable from historical anchored geometry',()=>{
 const newer=frames.map(f=>[...f]);newer[0][8]=2;
 const pages=newer.map(f=>parseResponse(Uint8Array.from(f)));
 assert.equal(assembleMotionObservation(pages).schema,2);
 assert.equal(assemblePhaseEstimates([0,1,2,8,9].map(i=>pages[i])).observationSchema,2);
 assert.equal(assembleMotionObservation(fixture()).schema,1);
});

import {recordingText} from '../lib/exo-walk-recording.ts';
import {parseRecordingPlayback} from '../lib/exo-recording-playback.ts';
test('recording preserves observation contract generation for unanchored geometry',()=>{
 const meta={id:'v2',startedAt:'2026-11-26T00:00:00Z',count:1,schema:2,events:[],context:{phaseObservationSchema:2}};
 const sample={streamSequence:1,sampleSequence:1,timestampMs:1000,receivedIsoTime:'2026-11-26T00:00:01Z',receivedChannelMask:384,leftTimePhasePercent:10,rightTimePhasePercent:60,leftGeometryPhasePercent:12,rightGeometryPhasePercent:62};
 const csv=recordingText(meta,[sample],'csv');
 const lines=csv.trim().split(/\r?\n/),at=lines[0].split(',').indexOf('phaseObservationSchema');
 assert.ok(at>=0);assert.equal(lines[1].split(',')[at],'"2"');
 assert.equal(JSON.parse(recordingText(meta,[sample],'jsonl').split('\n')[0]).context.phaseObservationSchema,2);
 assert.equal(parseRecordingPlayback(csv,'v2.csv').segments[0].samples[0].leftGeometryPhasePercent,12);
});
