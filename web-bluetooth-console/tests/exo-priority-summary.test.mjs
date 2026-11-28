import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {parseTelemetryPacket} from '../lib/exo-ble-protocol.ts';
import {TelemetryStreamAccumulator,telemetrySamplesToCsv,telemetrySamplesToJsonl} from '../lib/exo-telemetry-stream.ts';
import {parseRecordingPlayback} from '../lib/exo-recording-playback.ts';
import {SCOPE_CHANNELS,scopeValue,scopeWindow,scopePaths,scopeMissingReason} from '../lib/exo-scope.ts';
import {WalkRecorder,recordingText} from '../lib/exo-walk-recording.ts';
const frames=JSON.parse(readFileSync(new URL('./fixtures/priority-summary-v1.json',import.meta.url)));
const sequence=f=>new DataView(Uint8Array.from(f).buffer).getUint32(6,true);
const accept=(a,p)=>p.kind==='resetSummary'||p.kind==='afoSummary'?a.acceptPrioritySummary(p):p.kind==='phaseCore'?a.acceptPhaseCore(p):a.accept(p);
function collect(fs=frames){const a=new TelemetryStreamAccumulator(),rows=new Map();for(const f of fs){const r=accept(a,parseTelemetryPacket(Uint8Array.from(f)));if(r)rows.set(r.sample.sampleSequence,r.sample);}return [...rows.values()];}
const ch=k=>SCOPE_CHANNELS.find(c=>c.traceKind===k);
test('native priority packets work without a single detailed page; no changes to main phases or permit',()=>{
 const rows=collect(),base=collect(frames.filter(f=>f[1]<14));
 assert.equal(rows.length,4);
 for(const [i,s] of rows.entries()) {
  assert.equal(s.phaseTraceWords,undefined);assert.equal(s.afoAuxWords,undefined);
  for(const k of ['leftPhasePercent','rightPhasePercent','leftTimePhasePercent','rightTimePhasePercent','leftGeometryPhasePercent','rightGeometryPhasePercent','phaseCore','outputAllowed'])assert.deepEqual(s[k],base[i][k]);
  assert.equal(s.resetSummary[0].count,0);assert.equal(s.afoSummary[1].frequencyHz,1.25);assert.equal(s.afoSummary[1].sampleAgeMs,4);
 }
 assert.equal(scopeValue(rows[0],ch('afoReference'),'left'),20);
 assert.equal(scopeValue(rows[2],ch('afoReference'),'left'),null);
 assert.equal(scopeValue(rows[2],ch('afoFrequency'),'left'),1.25);
 assert.equal(scopeValue(rows[3],ch('afoReference'),'left'),50);
 assert.match(scopeMissingReason(rows[2],ch('afoReference'),'left'),/未跟踪/);
 assert.deepEqual(rows.map(s=>s.resetSummary[1].count),[0,1,1,2]);
 assert.equal(rows[1].resetSummary[1].resetMs,1030);
 assert.equal(rows[1].resetSummary[1].observationReasons,4096|8);
 assert.equal(rows[3].resetSummary[1].resetMs,1250);
});
test('lost first reset packet is recovered from sticky next-sample copy; absent AFO does not borrow previous',()=>{
 const rows=collect(frames.filter(f=>!(sequence(f)===2&&f[1]>=14)));
 assert.equal(rows[1].resetSummary,undefined);assert.equal(rows[1].afoSummary,undefined);
 assert.equal(rows[2].resetSummary[1].count,1);assert.equal(rows[2].resetSummary[1].resetMs,1030);
 assert.equal(scopeValue(rows[1],ch('afoReference'),'right'),null);
 assert.equal(scopePaths(scopeWindow(rows,10),ch('afoReference'),'right',10,[0,100],10).length,2);
});
test('duplicates and within-stream reordering accepted; conflicting copies stay invalid',()=>{
 const reversed=[...frames.filter(f=>f[1]<14),...frames.filter(f=>f[1]>=14).reverse()];
 assert.deepEqual(collect(reversed).map(s=>s.afoSummary),collect().map(s=>s.afoSummary));
 const target=frames.find(f=>sequence(f)===2&&f[1]===15&&f[2]===1),bad=[...target];bad[14]^=1;
 assert.deepEqual(collect([...frames,target]).map(s=>s.afoSummary),collect().map(s=>s.afoSummary));
 const rows=collect([...frames,bad,target]);assert.equal(rows[1].afoSummary[1],null);assert.equal(rows[1].afoSummaryConflictMask,2);
 assert.equal(scopeValue(rows[1],ch('afoReference'),'right'),null);
 const reset=frames.find(f=>sequence(f)===2&&f[1]===14&&f[2]===1),badReset=[...reset];badReset[17]^=1;
 assert.equal(collect([...frames,badReset,reset])[1].resetSummaryConflictMask,2);
 const other=frames.map(f=>f[1]>=14?f.map((x,i)=>i===4?x+1:x):f);
 assert.ok(collect(other).every(s=>!s.afoSummary&&!s.resetSummary));
});
test('wrong timestamps, invalid flags, future reset times and hostile replay data rejected',()=>{
 const target=frames.find(f=>f[1]===15),bad=[...target];bad[10]^=1;
 assert.equal(collect([...frames,bad])[0].afoSummaryConflictMask,1);
 const invalid=[...target];invalid[3]&=~16;assert.throws(()=>parseTelemetryPacket(Uint8Array.from(invalid)));
 const r=frames.find(f=>f[1]===14&&f[2]===1&&sequence(f)===2),future=[...r];future[13]=127;
 assert.equal(collect([...frames,future])[1].resetSummaryConflictMask,2);
 const rows=collect();rows[0].afoSummary[0].outputMs++;
 assert.throws(()=>parseRecordingPlayback(telemetrySamplesToJsonl(rows),'bad.jsonl'),/时间/);
});
test('invalid windows break AFO line even when current value recovered; old CSV still readable',()=>{
 const rows=collect(),paths=scopePaths(scopeWindow(rows,10),ch('afoReference'),'right',10,[0,100],10);
 assert.ok(paths.length>=2); // hidden invalid sample and mapping refresh at sample 2
 const old=collect(frames.filter(f=>f[1]<14));
 assert.equal(parseRecordingPlayback(telemetrySamplesToCsv(old),'old.csv').sampleCount,4);
 for(const s of old)assert.equal(scopeValue(s,ch('afoReference'),'right'),null);
});
test('CSV and JSONL roundtrip priority evidence and old channels',()=>{
 const rows=collect();
 for(const [name,text] of [['a.csv',telemetrySamplesToCsv(rows)],['a.jsonl',telemetrySamplesToJsonl(rows)]]) {
  const back=parseRecordingPlayback(text,name).segments[0].samples;
  assert.deepEqual(back.map(s=>s.resetSummary),rows.map(s=>s.resetSummary));
  assert.deepEqual(back.map(s=>s.afoSummary),rows.map(s=>s.afoSummary));
 }
});
test('recorder accepts late priority update for same sample and exports it',async()=>{
 const rows=collect(),db=new Map(),recorder=new WalkRecorder('priority',{},async(meta,batch)=>{for(const row of batch)db.set(row.key,structuredClone(row));});
 for(const s of rows)recorder.accept({...s,afoSummary:undefined,resetSummary:undefined});await recorder.flush();
 for(const s of rows)recorder.accept(s);await recorder.flush();
 const saved=[...db.values()].map(r=>r.sample);assert.equal(saved.length,4);
 for(const format of ['csv','jsonl']) {
  const replay=parseRecordingPlayback(recordingText(recorder.meta,saved,format),'priority').segments[0].samples;
  assert.deepEqual(replay.map(s=>s.resetSummary),rows.map(s=>s.resetSummary));
  assert.deepEqual(replay.map(s=>s.afoSummary),rows.map(s=>s.afoSummary));
 }
});
test('MTU 23 individual notifications and MTU 247 batches decode identical priority evidence',async()=>{
 const {parseTelemetryNotification}=await import('../lib/exo-ble-protocol.ts');
 const packets=frames.filter(f=>f[1]>=14);
 for(const capacity of [1,2,4,7]) {
  const decoded=[];
  for(let i=0;i<packets.length;i+=capacity)decoded.push(...parseTelemetryNotification(Uint8Array.from(packets.slice(i,i+capacity).flat())));
  assert.deepEqual(decoded,packets.map(f=>parseTelemetryPacket(Uint8Array.from(f))));
 }
});
test('freshness and unknown sample age suppress AFO; conflicts do not restore stale values',()=>{
 const rows=collect();
 for(const changes of [{flags:0,frequencyHz:null,referencePercent:null},{sampleAgeMs:null}]) {
  const s=structuredClone(rows[0]);Object.assign(s.afoSummary[0],changes);
  assert.equal(scopeValue(s,ch('afoReference'),'left'),null);
  assert.equal(scopeValue(s,ch('afoFrequency'),'left'),null);
 }
 const s=structuredClone(rows[0]);s.afoSummaryConflictMask=1;
 assert.equal(scopeValue(s,ch('afoReference'),'left'),null);
});
