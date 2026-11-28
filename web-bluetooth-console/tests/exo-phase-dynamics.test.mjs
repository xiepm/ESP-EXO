import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {parseTelemetryPacket} from '../lib/exo-ble-protocol.ts';
import {TelemetryStreamAccumulator,telemetrySamplesToCsv,telemetrySamplesToJsonl} from '../lib/exo-telemetry-stream.ts';
import {parseRecordingPlayback} from '../lib/exo-recording-playback.ts';
import {decodePhaseTrace,validatePhaseTrace} from '../lib/exo-phase-trace.ts';
import {SCOPE_CHANNELS,scopeValue,scopeWindow,scopePaths} from '../lib/exo-scope.ts';
import {validatePhaseDynamics} from '../lib/exo-phase-dynamics.ts';
const frames=JSON.parse(readFileSync(new URL('./fixtures/phase-dynamics-v1.json',import.meta.url)));
const accept=(a,p)=>p.kind==='phaseDynamics'?a.acceptPhaseDynamics(p):p.kind==='phaseCore'?a.acceptPhaseCore(p):p.kind==='phaseTrace'?a.acceptPhaseTrace(p):a.accept(p);
function collect(input=frames){const a=new TelemetryStreamAccumulator(),rows=new Map();for(const f of input){const r=accept(a,parseTelemetryPacket(Uint8Array.from(f)));if(r)rows.set(r.sample.sampleSequence,r.sample);}return [...rows.values()];}
test('native schema3 and priority dynamics share same control frame, both legs and signed rate',()=>{
 const rows=collect();assert.equal(rows.length,3);
 const s=rows[1];for(let side=0;side<2;side++) {
  const c=s.phaseDynamics[side],d=decodePhaseTrace(s.phaseTraceWords[side]);
  assert.equal(d.schema,3);assert.equal(c.frequencyHz,1);assert.equal(c.frequencyRateHzS,-.125);assert.equal(c.uncertaintyPercent,12);
  assert.equal(c.state,2);assert.equal(c.mode,1);assert.equal(d.dynamics.predictionHorizonUs,90000);
  assert.ok(Math.abs(d.dynamics.frequencySpreadHz-.05)<1e-6);assert.equal(d.events[0].id,'9007199254740993');
 }
 assert.equal(rows[2].phaseDynamics[0].referenceValid,false);assert.equal(rows[2].phaseDynamics[1].referenceValid,true);
 const invalid=structuredClone(s.phaseTraceWords[0]);invalid[170]=32;assert.throws(()=>validatePhaseTrace(invalid));
});
test('dynamics survive complete detailed-page loss, CSV and JSONL; missing packets stay gaps',()=>{
 const rows=collect(frames.filter(f=>f[1]!==8));assert.ok(rows.every(s=>!s.phaseTraceWords));
 const frequency=SCOPE_CHANNELS.find(c=>c.traceKind==='frequency');
 for(const s of rows){assert.equal(scopeValue(s,frequency,'left'),1);assert.equal(scopeValue(s,frequency,'right'),1);}
 for(const text of [telemetrySamplesToCsv(rows),telemetrySamplesToJsonl(rows)]) {
  const restored=parseRecordingPlayback(text,'dynamics').segments[0].samples;
  assert.deepEqual(restored.map(s=>s.phaseDynamics),rows.map(s=>s.phaseDynamics));
 }
 const missing={...rows[1],phaseDynamics:[null,null]};
 assert.equal(scopeValue(missing,frequency,'left'),null);
 assert.ok(scopePaths(scopeWindow([rows[0],missing,rows[2]],10),frequency,'left',10,[0,3],10).length>=2);
});
test('wrong timestamp/conflicting duplicate revokes only that side and cannot resurrect',()=>{
 const target=frames.find(f=>f[1]===11&&f[2]===0),bad=[...target];bad[10]^=1;
 const s=collect([...frames,bad,target])[0];assert.equal(s.phaseDynamicsConflictMask,1);
 assert.equal(s.phaseDynamics[0],null);assert.ok(s.phaseDynamics[1]);
 assert.equal(scopeValue(s,SCOPE_CHANNELS.find(c=>c.traceKind==='frequency'),'left'),null,'conflict cannot fall back to detailed values');
 const only=collect(frames.filter(f=>f[1]===11));assert.equal(only.length,0,'unannounced frames cannot create samples');
});
test('unavailable rate, nonfinite values and contradictory presence bits are explicit',()=>{
 const c=collect()[0].phaseDynamics[0];
 assert.throws(()=>validatePhaseDynamics({...c,frequencyHz:NaN}));
 assert.throws(()=>validatePhaseDynamics({...c,flags:1}));
 assert.throws(()=>validatePhaseDynamics({...c,flags:0,frequencyHz:null,frequencyRateHzS:null,uncertaintyPercent:null,mode:0}));
 validatePhaseDynamics({...c,flags:1,frequencyRateHzS:null});
});
