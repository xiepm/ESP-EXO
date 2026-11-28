import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {parseTelemetryPacket,parseTelemetryNotification,encodeRequest,encodeTelemetryStartPayload,Opcode,TelemetryChannel} from '../lib/exo-ble-protocol.ts';
import {TelemetryStreamAccumulator,telemetrySamplesToCsv} from '../lib/exo-telemetry-stream.ts';
import {SCOPE_CHANNELS,scopeWindow,scopePaths} from '../lib/exo-scope.ts';
import {parseRecordingPlayback} from '../lib/exo-recording-playback.ts';
const frames=JSON.parse(readFileSync(new URL('./fixtures/phase-stream-v1.json',import.meta.url),'utf8'));
function samples(){const a=new TelemetryStreamAccumulator(),points=new Map();for(const f of frames){const r=a.accept(parseTelemetryPacket(Uint8Array.from(f)));if(r)points.set(r.sample.sampleSequence,r.sample);}return [...points.values()];}
test('native queue frames decode as distinct A/B channels on the same sample clock',()=>{
 const p=samples();assert.equal(p.length,59);
 assert.equal(p[1].leftTimePhasePercent,10);assert.equal(p[1].leftGeometryPhasePercent,18);
 assert.equal(p[1].rightTimePhasePercent,60);assert.equal(p[1].rightGeometryPhasePercent,68);
 assert.equal(p[16].leftGeometryPhasePercent,null);assert.equal(p[16].leftTimePhasePercent,60);
 assert.equal(p[25].rightGeometryPhasePercent,null);
 assert.equal(p.at(-1).timestampMs,6900);assert.equal(p.at(-1).sampleSequence,60);
 assert.equal(p[0].receivedChannelMask,1|8|128|256);
 const batch=Uint8Array.from(frames.slice(0,4).flat());assert.equal(parseTelemetryNotification(batch).length,4);
});
test('real A/B paths break at wraps, invalid samples and dropped frames',()=>{
 const points=scopeWindow(samples(),10);
 const a=SCOPE_CHANNELS.find(c=>c.bit===TelemetryChannel.PHASE_TIME),b=SCOPE_CHANNELS.find(c=>c.bit===TelemetryChannel.PHASE_GEOMETRY);
 const pa=scopePaths(points,a,'left',10,[0,100],10),pb=scopePaths(points,b,'left',10,[0,100],10);
 assert.ok(pa.length>=6);assert.ok(pb.length>pa.length);assert.notDeepEqual(pa,pb);
 assert.ok(pa.some(d=>d.includes(' L')),'continuous paths must actually contain connected sampled points');
 assert.deepEqual(scopePaths(points.map(p=>({...p,sample:{...p.sample,leftGeometryPhasePercent:null}})),b,'left',10,[0,100],10),[]);
});
test('opt-in preserves legacy mask and refuses malformed phase frames',()=>{
 assert.deepEqual([...encodeRequest(Opcode.GET_PHASE_STREAM,1)],[1,44,1,0]);
 assert.deepEqual([...encodeTelemetryStartPayload({rateHz:10,channelMask:8,observationPhases:true})],[10,8,32]);
 assert.throws(()=>encodeTelemetryStartPayload({rateHz:10,channelMask:1,observationPhases:true}));
 assert.throws(()=>encodeRequest(Opcode.START_TELEMETRY,1,Uint8Array.of(10,1,32)));
 const f=Uint8Array.from(frames[2]);f[2]=1;assert.throws(()=>parseTelemetryPacket(f));
 f[2]=8;new DataView(f.buffer).setUint16(16,10000,true);assert.throws(()=>parseTelemetryPacket(f));
});
test('A/B series survive CSV export and replay without modifying control phase',()=>{
 const p=samples(),csv=telemetrySamplesToCsv(p);
 const data=parseRecordingPlayback(csv,'phase.csv');
 assert.equal(data.segments[0].samples[1].leftTimePhasePercent,10);
 assert.equal(data.segments[0].samples[1].leftGeometryPhasePercent,18);
 assert.equal(data.segments[0].samples[1].leftPhasePercent,10);
});
