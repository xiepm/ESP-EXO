import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {parseTelemetryPacket,encodeTelemetryStartPayload,encodeRequest,Opcode} from '../lib/exo-ble-protocol.ts';
import {TelemetryStreamAccumulator,telemetrySamplesToCsv,telemetrySamplesToJsonl} from '../lib/exo-telemetry-stream.ts';
import {decodePhaseTrace,validatePhaseTrace,PHASE_TRACE_CSV_FIELDS,phaseTraceCsvValues} from '../lib/exo-phase-trace.ts';
import {parseRecordingPlayback} from '../lib/exo-recording-playback.ts';
import {WalkRecorder,recordingText} from '../lib/exo-walk-recording.ts';
const frames=JSON.parse(readFileSync(new URL('./fixtures/phase-trace-v1.json',import.meta.url),'utf8'));
const packet=f=>parseTelemetryPacket(Uint8Array.from(f));
const accept=(a,p)=>p.kind==='phaseCore'?a.acceptPhaseCore(p):p.kind==='phaseTrace'?a.acceptPhaseTrace(p):a.accept(p);
function collect(input=frames){const a=new TelemetryStreamAccumulator(),rows=new Map();for(const f of input){const r=accept(a,packet(f));if(r)rows.set(r.sample.sampleSequence,r.sample);}return {a,samples:[...rows.values()]};}
const clone=x=>structuredClone(x);
test('native trace preserves A/B/control timing, >2^53 event identity and between-sample events',()=>{
 const {samples}=collect();assert.equal(samples.length,3);
 for(const s of samples){assert.ok(s.phaseTraceExpected);assert.equal(s.phaseTraceConflictMask,undefined);assert.ok(s.phaseTraceWords.every(Boolean));}
 const s=samples[1],d=decodePhaseTrace(s.phaseTraceWords[0]);
 assert.equal(d.controlSequence,11);assert.equal(d.controlUs,1100000);
 assert.equal(d.timeObservedUs,1099000);assert.equal(d.geometryObservedUs,1065000);
 assert.equal(d.estimatorState,2);assert.equal(d.motionState,3);assert.equal(d.windowTicks,10);
 assert.equal(d.geometryUpdates,10);assert.ok(d.deltaValid);assert.ok(Math.abs(d.predictionDelta-.1)<1e-6);
 assert.equal(d.diagnostic.controlSequence,11);assert.equal(d.diagnostic.stages[0],2);assert.equal(d.diagnostic.stages[8],1);
 assert.deepEqual(d.events.map(e=>e.id),['9007199254740993','9007199254740994']);
 assert.deepEqual(d.events.map(e=>[e.teUs,e.tcUs,e.controlSequence,e.accepted]),[[980000,1030000,4,true],[1020000,1070000,8,false]]);
 assert.equal(d.events[1].rejection,4);
 assert.ok(Math.abs(d.timePhase*100-s.leftTimePhasePercent)<.001);
 assert.ok(Math.abs(d.geometryPhase*100-s.leftGeometryPhasePercent)<.001);
 assert.ok(Math.abs(d.phase*100-s.leftPhasePercent)<.001);
 assert.equal(decodePhaseTrace(samples[2].phaseTraceWords[0]).events.length,0);
});
test('trace start requires supported rate, A/B and no separate diagnostic stream',()=>{
 assert.deepEqual([...encodeTelemetryStartPayload({rateHz:10,channelMask:8,observationPhases:true,phaseTrace:true})],[10,8,48]);
 for(const options of [{rateHz:20,channelMask:8,observationPhases:true},{rateHz:10,channelMask:8},{rateHz:10,channelMask:8,observationPhases:true,assistDiagnostics:true}])
  assert.throws(()=>encodeTelemetryStartPayload({...options,phaseTrace:true}));
 assert.throws(()=>encodeRequest(Opcode.START_TELEMETRY,1,Uint8Array.of(20,8,48)));
});
test('out-of-order pages are joined by exact sample and side, missing side stays missing',()=>{
 const first=frames.filter(f=>new DataView(Uint8Array.from(f).buffer).getUint32(f[1]===8?6:6,true)===1);
 const marker=first.filter(f=>f[1]!==8),pages=first.filter(f=>f[1]===8);
 const complete=collect([...marker,...pages.toReversed()]).samples[0];assert.ok(complete.phaseTraceWords.every(Boolean));
 const partial=collect([...marker,...pages.filter(f=>!(f[2]===1&&f[3]===2))]).samples[0];
 assert.ok(partial.phaseTraceWords[0]);assert.equal(partial.phaseTraceWords[1],null);
 assert.equal(decodePhaseTrace(partial.phaseTraceWords[0]).events.length,0);
 const absent=collect(marker).samples[0];assert.equal(absent.phaseTraceExpected,true);assert.equal(absent.phaseTraceWords,undefined);
 assert.equal(collect(pages).samples.length,0,'unannounced trace cannot create a waveform sample');
});
test('conflicting page revokes an already completed side and cannot resurrect it',()=>{
 const first=frames.filter(f=>new DataView(Uint8Array.from(f).buffer).getUint32(6,true)===1);
 const bad=clone(first.find(f=>f[1]===8&&f[2]===0&&f[3]===8));bad[10]^=1;
 const {samples}=collect([...first,bad,...first.filter(f=>f[1]===8)]),s=samples[0];
 assert.equal(s.phaseTraceConflictMask,1);assert.equal(s.phaseTraceWords[0],null);assert.ok(s.phaseTraceWords[1]);
});
test('wrong paired control timestamp and mismatched torque sequence are rejected',()=>{
 const f=clone(frames);const timestampPage=f.find(x=>x[1]===8&&x[2]===1&&x[3]===2);timestampPage[10]^=1;
 const s=collect(f).samples[0];assert.equal(s.phaseTraceConflictMask,3);assert.deepEqual(s.phaseTraceWords,[null,null]);
 const w=clone(collect().samples[0].phaseTraceWords[0]);w[121]++;assert.throws(()=>validatePhaseTrace(w),/同一控制帧/);
});
test('CSV, JSONL and recorder updates preserve full trace, loss and partial diagnostics',async()=>{
 const {samples}=collect(),rows=new Map(),r=new WalkRecorder('trace',{phaseTraceSchema:1},async(_,batch)=>{for(const row of batch)rows.set(row.key,clone(row));});
 const partial={...samples[0],phaseTraceWords:[null,null]};r.accept(partial);await r.flush();
 for(const s of samples)r.accept(s);await r.flush();assert.equal(rows.size,3);
 assert.deepEqual([...rows.values()][0].sample.phaseTraceWords,samples[0].phaseTraceWords);
 samples[2]={...samples[2],phaseTraceConflictMask:1,phaseTraceWords:[null,samples[2].phaseTraceWords[1]]};
 samples[1].phaseTraceWords[0][87]=3;
 for(const text of [telemetrySamplesToCsv(samples),telemetrySamplesToJsonl(samples),recordingText(r.meta,samples,'csv'),recordingText(r.meta,samples,'jsonl')]) {
  const restored=parseRecordingPlayback(text,'trace').segments[0].samples;
  assert.deepEqual(restored.map(s=>s.phaseTraceWords),samples.map(s=>s.phaseTraceWords));
  assert.equal(restored[2].phaseTraceConflictMask,1);assert.equal(restored[1].phaseTraceWords[0][87],3);
 }
 assert.equal(phaseTraceCsvValues(true,0,samples[0].phaseTraceWords).length,PHASE_TRACE_CSV_FIELDS.length);
 const legacy={...samples[0]};delete legacy.phaseTraceWords;delete legacy.phaseTraceExpected;
 const old=parseRecordingPlayback(telemetrySamplesToJsonl([legacy]),'legacy').segments[0].samples[0];assert.equal(old.phaseTraceExpected,undefined);
});


test('event timing resolution uses reserved bits and old recordings retain unknown resolution',()=>{
 const w=clone(collect().samples[1].phaseTraceWords[0]);
 assert.equal(decodePhaseTrace(w).events[0].timingResolutionUs,null);
 w[160]|=3<<8;validatePhaseTrace(w);
 assert.equal(decodePhaseTrace(w).events[0].timingResolutionUs,12000);
 assert.equal(decodePhaseTrace(w).events[0].timingResolutionSaturated,false);
 w[160]=(w[160]&255)|(255<<8);validatePhaseTrace(w);
 assert.equal(decodePhaseTrace(w).events[0].timingResolutionSaturated,true);
 const text=phaseTraceCsvValues(true,0,[w,null]).find(x=>typeof x==='string'&&x.includes('timingResolutionUs'));
 assert.ok(text.includes('1020000'));
});

test('schema 2 preserves portrait parameters and transient reversal maxima without changing schema 1',()=>{
 const v2=JSON.parse(readFileSync(new URL('./fixtures/phase-trace-v2.json',import.meta.url),'utf8'));
 const {samples}=collect(v2),d=decodePhaseTrace(samples[1].phaseTraceWords[0]),g=d.geometryDiagnostic;
 assert.equal(d.schema,2);assert.equal(g.available,true);assert.equal(g.center,10);assert.equal(g.amplitude,20);
 assert.ok(Math.abs(g.x-.2)<1e-6);assert.ok(Math.abs(g.y-.9)<1e-6);assert.equal(g.backwardCycle,0);
 assert.ok(Math.abs(g.windowMaxBackwardCycle-.04)<1e-6);assert.equal(g.windowMaxBackwardDurationUs,70000);
 assert.equal(g.windowReversalStates,3);assert.equal(g.reversalState,0);
 assert.equal(d.events[0].id,'9007199254740993');
 assert.equal(decodePhaseTrace(collect().samples[0].phaseTraceWords[0]).geometryDiagnostic,null);
 for(const text of [telemetrySamplesToCsv(samples),telemetrySamplesToJsonl(samples)]) {
  assert.deepEqual(parseRecordingPlayback(text,'v2').segments[0].samples.map(s=>s.phaseTraceWords),samples.map(s=>s.phaseTraceWords));
 }
 const values=phaseTraceCsvValues(true,0,samples[2].phaseTraceWords),fields=Object.fromEntries(PHASE_TRACE_CSV_FIELDS.map((k,i)=>[k,values[i]]));
 assert.equal(fields.leftTraceFinalPhasePercent,null);assert.equal(fields.leftTraceAssistAllowed,false);
 assert.ok(fields.leftTraceInternalPhasePercent>0);assert.equal(fields.rightTraceAssistAllowed,true);
});

test('internal prediction, final reference and permission remain separate; missing trace creates a real gap',async()=>{
 const {SCOPE_CHANNELS,scopeWindow,scopeValue,scopeLatest,scopePaths}=await import('../lib/exo-scope.ts');
 const v2=JSON.parse(readFileSync(new URL('./fixtures/phase-trace-v2.json',import.meta.url),'utf8'));
 const {samples}=collect(v2),s=samples[2];
 const prediction=SCOPE_CHANNELS.find(c=>c.traceKind==='prediction'),permission=SCOPE_CHANNELS.find(c=>c.traceKind==='permission');
 const final=SCOPE_CHANNELS.find(c=>c.bit===8);
 assert.ok(scopeValue(s,prediction,'left')>0);assert.equal(scopeValue(s,final,'left'),null);
 assert.equal(scopeValue(s,permission,'left'),0);assert.equal(scopeValue(s,permission,'right'),1);
 const missing={...s,sampleSequence:s.sampleSequence+1,timestampMs:s.timestampMs+100,phaseTraceWords:[null,null]};
 const recovered={...s,sampleSequence:s.sampleSequence+2,timestampMs:s.timestampMs+200};
 let points=scopeWindow([...samples,missing],10);
 assert.equal(scopeLatest(points,prediction).sample,missing);assert.equal(scopeValue(missing,prediction,'left'),null);
 assert.equal(scopeValue(missing,permission,'left'),null,'missing is not permission=0');
 points=scopeWindow([...samples,missing,recovered],10);
 assert.equal(scopePaths(points,prediction,'left',10,[0,100],10).length,2);
 const paths=scopePaths(points,permission,'left',10,[0,1],10);
 assert.equal(paths.length,2);assert.ok(paths[0].includes(' H'));assert.ok(paths[0].includes(' V'));
});


test('priority core preserves both predictions and permission with all detailed trace pages lost',async()=>{
 const input=JSON.parse(readFileSync(new URL('./fixtures/phase-core-v1.json',import.meta.url),'utf8'));
 const {samples}=collect(input.filter(f=>f[1]!==8));
 const {SCOPE_CHANNELS,scopeValue,scopeMissingReason}=await import('../lib/exo-scope.ts');
 const prediction=SCOPE_CHANNELS.find(c=>c.traceKind==='prediction'),permission=SCOPE_CHANNELS.find(c=>c.traceKind==='permission');
 assert.equal(samples.length,3);assert.equal(samples[2].phaseTraceWords,undefined);
 assert.equal(scopeValue(samples[2],prediction,'left'),33);assert.equal(scopeValue(samples[2],prediction,'right'),53);
 assert.equal(scopeValue(samples[2],permission,'left'),0);assert.equal(scopeValue(samples[2],permission,'right'),1);
 assert.equal(samples[2].leftPhasePercent,null);assert.equal(samples[2].rightPhasePercent,53);
 assert.equal(scopeMissingReason(samples[2],prediction,'right'),null);
 for(const text of [telemetrySamplesToCsv(samples),telemetrySamplesToJsonl(samples)]) {
  const restored=parseRecordingPlayback(text,'core').segments[0].samples;
  assert.deepEqual(restored.map(s=>s.phaseCore),samples.map(s=>s.phaseCore));
  assert.equal(scopeValue(restored[2],prediction,'right'),53);
 }
 const missing=collect(input.filter(f=>f[1]!==8&&!(f[1]===10&&new DataView(Uint8Array.from(f).buffer).getUint32(6,true)===3))).samples[2];
 assert.equal(scopeValue(missing,prediction,'right'),null);assert.equal(scopeValue(missing,permission,'right'),null);
 assert.equal(scopeMissingReason(missing,prediction,'right'),'追溯缺失');
});

test('core same-sample conflicts revoke states; invalid permit and timestamp mismatch cannot fill gaps',()=>{
 const input=JSON.parse(readFileSync(new URL('./fixtures/phase-core-v1.json',import.meta.url),'utf8'));
 const first=input.filter(f=>new DataView(Uint8Array.from(f).buffer).getUint32(6,true)===1);
 const core=clone(first.find(f=>f[1]===10)),bad=clone(core);bad[14]++;
 const s=collect([...first,bad,core]).samples[0];assert.equal(s.phaseCore,null);assert.equal(s.phaseCoreConflict,true);
 for(const text of [telemetrySamplesToCsv([s]),telemetrySamplesToJsonl([s])]) {
  const restored=parseRecordingPlayback(text,'badcore').segments[0].samples[0];
  assert.equal(restored.phaseCore,null);assert.equal(restored.phaseCoreConflict,true);
 }
 const mismatch=clone(core);mismatch[10]++;
 const wrong=collect([...first.filter(f=>f[1]!==10),mismatch]).samples[0];assert.equal(wrong.phaseCoreConflict,true);
 const invalid=clone(core);invalid[2]&=~16;assert.throws(()=>packet(invalid),/许可/);
});

test('direct-reference policy has an explicit extended-schema trace flag',()=>{
 const w=collect().samples[0].phaseTraceWords[0].slice(0,140);
 while(w.length<200)w.push(0);
 w[0]=3;w[1]=200;w[3]=0;w[2]|=512;
 validatePhaseTrace(w);
 assert.equal(decodePhaseTrace(w).flags&512,512);
 const invalid=w.slice();invalid[2]|=1024;
 assert.throws(()=>validatePhaseTrace(invalid));
 const legacy=w.slice(0,140);legacy[0]=1;legacy[1]=140;
 assert.throws(()=>validatePhaseTrace(legacy),'bypass flag belongs to extended schema 3');
});
