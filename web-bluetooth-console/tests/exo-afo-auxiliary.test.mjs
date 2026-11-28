import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {parseTelemetryPacket,encodeTelemetryStartPayload} from '../lib/exo-ble-protocol.ts';
import {TelemetryStreamAccumulator,telemetrySamplesToCsv,telemetrySamplesToJsonl} from '../lib/exo-telemetry-stream.ts';
import {decodeAfoAux,validateAfoAux,validateAfoAuxFrame} from '../lib/exo-afo-auxiliary.ts';
import {parseRecordingPlayback} from '../lib/exo-recording-playback.ts';
import {WalkRecorder,recordingText} from '../lib/exo-walk-recording.ts';
import {SCOPE_CHANNELS,scopeValue,scopeWindow,scopePaths} from '../lib/exo-scope.ts';
const frames=JSON.parse(readFileSync(new URL('./fixtures/afo-auxiliary-v1.json',import.meta.url)));
const seq=f=>new DataView(Uint8Array.from(f).buffer).getUint32(6,true);
const accept=(a,p)=>p.kind==='afoAuxiliary'?a.acceptAfoAux(p):p.kind==='phaseCore'?a.acceptPhaseCore(p):p.kind==='phaseTrace'?a.acceptPhaseTrace(p):a.accept(p);
function collect(fs=frames){const a=new TelemetryStreamAccumulator(),rows=new Map();for(const f of fs){const r=accept(a,parseTelemetryPacket(Uint8Array.from(f)));if(r)rows.set(r.sample.sampleSequence,r.sample);}return [...rows.values()];}
const channel=kind=>SCOPE_CHANNELS.find(c=>c.traceKind===kind);
test('native aux schema preserves exact identity, source time, independent origins and residual window',()=>{
 const rows=collect();assert.equal(rows.length,4);
 for(const s of rows)for(let i=0;i<2;i++) {
  assert.ok(s.afoAuxWords?.[i]);const d=decodeAfoAux(s.afoAuxWords[i]);
  assert.equal(d.eventId,String(9007199254740993n+BigInt(i)));assert.equal(d.outputUs-d.sampleUs,1000);
  assert.equal(d.oscillatorOrigin,1);assert.equal(d.referenceOrigin,2);assert.equal(d.flags&1024,0);
  assert.equal(d.frequencyHz,1.25);assert.equal(d.frequencyRateHzS,-.125);assert.equal(d.residualDeg,-1.25);assert.equal(d.residualRmsDeg,2.5);
  assert.equal(d.residualStartUs,500000);assert.equal(d.sourceCount,d.controlSequence);
 }
 assert.equal(decodeAfoAux(rows[1].afoAuxWords[0]).windowFlags,5);
 assert.equal(scopeValue(rows[2],channel('afoReference'),'left'),null);
 assert.equal(rows[2].leftPhasePercent,25);assert.equal(rows[2].phaseCore.flags&4,4);
 assert.ok(scopeValue(rows[3],channel('afoReference'),'left')>49);
});
test('old four phases/validity/permit stay byte-identical when auxiliary pages are absent',()=>{
 const base=collect(frames.filter(f=>f[1]!==12));
 for(const [i,s] of collect().entries())for(const key of ['leftPhasePercent','rightPhasePercent','leftTimePhasePercent','rightTimePhasePercent','leftGeometryPhasePercent','rightGeometryPhasePercent','phaseCore','phaseTraceWords','outputAllowed'])assert.deepEqual(s[key],base[i][key]);
 for(const s of base)assert.equal(scopeValue(s,channel('afoReference'),'left'),null);
});
test('page reordering and identical duplicates work; missing or conflicting pages never fill',()=>{
 const reordered=frames.filter(f=>f[1]!==12).concat(frames.filter(f=>f[1]===12).reverse());
 assert.deepEqual(collect(reordered).map(s=>s.afoAuxWords),collect().map(s=>s.afoAuxWords));
 const target=frames.find(f=>f[1]===12&&f[2]===0&&seq(f)===2);
 const missing=collect(frames.filter(f=>f!==target));assert.equal(scopeValue(missing[1],channel('afoReference'),'left'),null);assert.ok(missing[1].afoAuxWords[1]);
 const bad=[...target];bad[10]^=1;
 const conflict=collect([...frames,bad,target])[1];assert.equal(conflict.afoAuxWords[0],null);assert.equal(conflict.afoAuxConflictMask,1);assert.ok(conflict.afoAuxWords[1]);
 assert.deepEqual(collect([...frames,target]).map(s=>s.afoAuxWords),collect().map(s=>s.afoAuxWords));
 const foreign=frames.map(f=>f[1]===12?f.map((v,i)=>i===4?v+1:v):f);
 assert.ok(collect(foreign).every(s=>!s.afoAuxWords));
});
test('wrong capture time and cross-control identity rejected in either arrival order',()=>{
 const wrong=frames.map(f=>{const b=[...f];if(b[1]===12&&b[3]===1)b[16]^=1;return b;});
 assert.ok(collect(wrong).every(s=>s.afoAuxConflictMask===3));
 const s=collect()[1],pair=structuredClone(s.afoAuxWords);pair[0][4]++;
 assert.throws(()=>validateAfoAuxFrame(pair,s.timestampMs,s.phaseTraceWords));
 const w=structuredClone(s.afoAuxWords[0]);w[2]|=256;assert.throws(()=>validateAfoAux(w),/变化率/);
 const late=frames.filter(f=>f[1]!==8).concat(frames.filter(f=>f[1]===8));assert.deepEqual(collect(late).map(s=>s.afoAuxWords),collect().map(s=>s.afoAuxWords));
});
test('source resets, repeated integrated samples, invalid windows, mapping refresh and wrap break paths',()=>{
 const s=collect()[3],ref=channel('afoReference');
 const pair=[structuredClone(s),structuredClone(s)];pair[1].sampleSequence++;pair[1].timestampMs+=100;
 const paths=()=>scopePaths(scopeWindow(pair,10),ref,'left',10,[0,100],10);
 assert.equal(paths().length,2,'same integrated source must not draw across repeat');
 const w=pair[1].afoAuxWords[0];w[24]+=10000;w[8]+=10000;assert.equal(paths().length,1);
 for(const [index,value] of [[28,2],[12,2],[14,3],[111,1],[111,4],[111,8],[111,16]]){const old=w[index];w[index]=value;assert.equal(paths().length,2);w[index]=old;}
 pair[1].afoAuxWords[0]=null;assert.equal(paths().length,1);assert.ok(!paths()[0].includes(' L'));
});
test('CSV/JSONL roundtrip, saved late detail updates and old records without aux',async()=>{
 const rows=collect(),db=new Map(),r=new WalkRecorder('aux',{},async(meta,batch)=>{for(const row of batch)db.set(row.key,structuredClone(row));});
 for(const s of rows)r.accept({...s,afoAuxWords:undefined});await r.flush();
 for(const s of rows)r.accept(s);await r.flush();assert.equal(db.size,4);
 const saved=[...db.values()].map(r=>r.sample);assert.deepEqual(saved.map(s=>s.afoAuxWords),rows.map(s=>s.afoAuxWords));
 for(const text of [telemetrySamplesToCsv(rows),telemetrySamplesToJsonl(rows),recordingText(r.meta,saved,'csv'),recordingText(r.meta,saved,'jsonl')]) {
  const restored=parseRecordingPlayback(text,'aux').segments[0].samples;assert.deepEqual(restored.map(s=>s.afoAuxWords),rows.map(s=>s.afoAuxWords));
 }
 const old=rows.map(s=>{const n={...s};delete n.afoAuxExpected;delete n.afoAuxWords;return n;});
 assert.ok(parseRecordingPlayback(telemetrySamplesToCsv(old),'old').segments[0].samples.every(s=>!s.afoAuxExpected));
});
test('request opt-in requires trace and respects legacy command encoding',()=>{
 const old={rateHz:10,channelMask:127,observationPhases:true,phaseTrace:true};
 const a=encodeTelemetryStartPayload(old),b=encodeTelemetryStartPayload({...old,auxiliaryAfo:true});assert.equal(b[2]^a[2],8);
 assert.throws(()=>encodeTelemetryStartPayload({rateHz:10,channelMask:127,auxiliaryAfo:true}));
});
test('32-bit wire time wrap keeps exact 64-bit source time, while phase wrap breaks only its curve',()=>{
 const rows=[structuredClone(collect()[3]),structuredClone(collect()[3])];
 const u64=(w,i,n)=>{const b=BigInt(n);for(let k=0;k<4;k++)w[i+k]=Number((b>>BigInt(16*k))&65535n);};
 const f32=(w,i,n)=>{const v=new DataView(new ArrayBuffer(4));v.setFloat32(0,n,true);w[i]=v.getUint16(0,true);w[i+1]=v.getUint16(2,true);};
 for(let i=0;i<2;i++) {
  rows[i].sampleSequence=100+i;const ms=4294967250+i*100;rows[i].timestampMs=ms>>>0;delete rows[i].phaseTraceWords;
  for(const w of rows[i].afoAuxWords){u64(w,8,ms*1000);u64(w,20,ms*1000-1000);u64(w,24,ms*1000-1000);f32(w,74,i?.02:.98);}
  validateAfoAuxFrame(rows[i].afoAuxWords,rows[i].timestampMs);
 }
 const points=scopeWindow(rows,10);assert.ok(Math.abs(points[1].seconds-points[0].seconds-.1)<1e-8);
 assert.equal(scopePaths(points,channel('afoReference'),'left',10,[0,100],10).length,2);
 assert.equal(scopePaths(points,channel('afoFrequency'),'left',10,[0,3],10).length,1);
});
