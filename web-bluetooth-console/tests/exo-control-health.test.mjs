import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {ControlHealthAssembler,decodeHealth,HEALTH_CSV_FIELDS,healthCsvValues,validateHealthWords} from '../lib/exo-control-health.ts';
import {parseTelemetryPacket,parseTelemetryNotification,supportsAdaptiveBenchActive} from '../lib/exo-ble-protocol.ts';
import {supportsAssistDiagnostic} from '../lib/exo-assist-diagnostic.ts';
import {TelemetryStreamAccumulator,telemetrySamplesToCsv,telemetrySamplesToJsonl} from '../lib/exo-telemetry-stream.ts';
import {parseRecordingPlayback} from '../lib/exo-recording-playback.ts';
const frames=JSON.parse(readFileSync(new URL('./fixtures/control-health-0.11.32.json',import.meta.url),'utf8'));
const packets=()=>frames.map(x=>parseTelemetryPacket(Uint8Array.from(x)));
const wave=(n=1,type=5)=>{const b=new Uint8Array(20),v=new DataView(b.buffer);b.set([1,type,1,3]);v.setUint16(4,1,true);v.setUint32(6,n,true);v.setUint32(10,1000+n*100,true);return parseTelemetryPacket(b);};
const assemble=()=>{const a=new ControlHealthAssembler();let w;for(const p of packets())w=a.accept(p);return w;};
test('actual C timing and first fault decode with exact intervals and signed floats',()=>{
 const h=decodeHealth(assemble());assert.equal(h.frequencyHz,100);assert.equal(h.meanExecutionUs,3600);assert.equal(h.sequence,1099);
 assert.deepEqual(h.stageMax,[100,200,300,400,500,600,700,800]);
 const f=h.faults[0];assert.equal(f.detail,64);assert.equal(f.epoch,7);assert.equal(f.dtUs,10000);assert.equal(f.feedbackIntervalUs,10000);
 assert.deepEqual([f.previousAngle,f.angle,f.postAngle],[10,20,10]);assert.equal(f.postPresent,true);assert.equal(f.postValid,true);assert.equal(h.faults[1].present,false);
 assert.equal(healthCsvValues(true,assemble()).length,HEALTH_CSV_FIELDS.length);assert.equal(healthCsvValues(true).length,HEALTH_CSV_FIELDS.length);
});
test('type5 expects independent full health snapshot; never join missing parts or a different sample',()=>{
 const a=new TelemetryStreamAccumulator();const s=a.accept(wave()).sample;assert.equal(s.healthExpected,true);assert.equal(s.diagnosticExpected,true);
 for(const p of packets().slice(0,-1))assert.equal(a.acceptHealth(p),null);
 const done=a.acceptHealth(packets().at(-1));assert.deepEqual(done.sample.controlHealthWords,assemble());assert.equal(done.sample.assistDiagnosticWords,undefined);
 assert.equal(a.acceptHealth({...packets()[0],sampleSequence:2}),null);assert.equal(a.accept(wave(2)).sample.controlHealthWords,undefined);
 a.reset();assert.equal(a.acceptHealth(packets()[0]),null);
 const b=new TelemetryStreamAccumulator();b.accept(wave(1,3));assert.equal(b.acceptHealth(packets()[0]),null);
});
test('reordering and duplicates okay; conflicts poison snapshot; malformed/schema unknown rejected or ignored',()=>{
 const a=new ControlHealthAssembler();let w;for(const p of packets().reverse())w=a.accept(p);assert.deepEqual(w,assemble());
 const b=new ControlHealthAssembler(),p=packets()[0];b.accept(p);b.accept(p);assert.throws(()=>b.accept({...p,words:[99,...p.words.slice(1)]}));
 for(const p of packets())assert.equal(b.accept(p),null);
 const raw=Uint8Array.from(frames[0]);raw[2]=23;assert.throws(()=>parseTelemetryPacket(raw));raw[0]=2;assert.equal(parseTelemetryPacket(raw).kind,'unknown');
 assert.throws(()=>validateHealthWords(Array(115).fill(0)));
 const batch=Uint8Array.from([...wave().raw,...frames[0]]);assert.deepEqual(parseTelemetryNotification(batch).map(x=>x.kind),['sample','controlHealth']);
});
test('CSV/JSONL preserve immutable fault and explicit missing health on replay; legacy rows still load',()=>{
 const a=new TelemetryStreamAccumulator();a.accept(wave());let s;for(const p of packets())s=a.acceptHealth(p)?.sample??s;
 const missing=a.accept(wave(11)).sample;
 for(const [text,name] of [[telemetrySamplesToCsv([s,missing]),'health.csv'],[telemetrySamplesToJsonl([s,missing]),'health.jsonl']]){
  const p=parseRecordingPlayback(text,name).segments[0].samples;
  assert.deepEqual(p[0].controlHealthWords,assemble());assert.equal(p[1].healthExpected,true);assert.equal(p[1].controlHealthWords,undefined);
 }
 const old=a.accept(wave(12,1)).sample;assert.equal(parseRecordingPlayback(telemetrySamplesToCsv([old]),'old.csv').segments[0].samples[0].controlHealthWords,undefined);
});
test('32 is explicitly allowed; 34 stays unknown; partial word data and nonfinite floats remain distinguishable',()=>{
 assert.equal(supportsAssistDiagnostic({firmware:[0,11,32]}),true);assert.equal(supportsAssistDiagnostic({firmware:[0,11,49]}),false);
 assert.equal(supportsAdaptiveBenchActive({firmware:[0,11,32],capabilities:0xff7f,strategyId:5,strategyVersion:16}),true);
 const w=assemble();w[70]=0;w[71]=0x7fc0;assert.equal(decodeHealth(w).faults[0].angle,null);
 w[6]=65535;w[7]=65535;assert.equal(decodeHealth(w).frequencyHz,null);
});

test('0.11.33 preserves health wire format and remaining hard-fault evidence',()=>{
 const frames33=JSON.parse(readFileSync(new URL('./fixtures/control-health-0.11.33.json',import.meta.url),'utf8'));
 const a=new ControlHealthAssembler();let words;
 for(const frame of frames33)words=a.accept(parseTelemetryPacket(Uint8Array.from(frame)));
 const h=decodeHealth(words);assert.equal(h.faults[0].detail,1<<3);
 assert.deepEqual([h.faults[0].previousAngle,h.faults[0].angle,h.faults[0].postAngle],[10,200,10]);
 assert.equal(h.faults[0].postValid,true);assert.equal(h.frequencyHz,100);
 assert.equal(supportsAssistDiagnostic({firmware:[0,11,33]}),true);
 assert.equal(supportsAdaptiveBenchActive({firmware:[0,11,33],capabilities:0xff7f,strategyId:5,strategyVersion:16}),true);
 assert.equal(supportsAssistDiagnostic({firmware:[0,11,49]}),false);
});
