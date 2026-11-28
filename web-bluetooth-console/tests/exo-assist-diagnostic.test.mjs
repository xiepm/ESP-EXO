import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {parseTelemetryPacket,parseTelemetryNotification,encodeTelemetryStartPayload,encodeRequest,Opcode,supportsAdaptiveBenchActive} from '../lib/exo-ble-protocol.ts';
import {AssistDiagnosticAssembler,decodeDiagnosticWords,validateDiagnosticWords,supportsAssistDiagnostic,DIAGNOSTIC_CSV_FIELDS,diagnosticCsvValues} from '../lib/exo-assist-diagnostic.ts';
import {TelemetryStreamAccumulator,telemetrySamplesToCsv} from '../lib/exo-telemetry-stream.ts';
import {parseRecordingPlayback} from '../lib/exo-recording-playback.ts';
import {WalkRecorder,recordingText} from '../lib/exo-walk-recording.ts';
const bytes=JSON.parse(readFileSync(new URL('./fixtures/assist-diagnostic-0.11.31.json',import.meta.url),'utf8'));
const packets=()=>bytes.map(b=>parseTelemetryPacket(Uint8Array.from(b)));
function wave(seq=1,stream=1,diagnostic=true){const f=new Uint8Array(20),v=new DataView(f.buffer);f.set([1,diagnostic?3:1,1,3]);v.setUint16(4,stream,true);v.setUint32(6,seq,true);v.setUint32(10,1000+seq*100,true);return parseTelemetryPacket(f);}
function assembled(){const a=new AssistDiagnosticAssembler();let words;for(const p of packets())words=a.accept(p);return words;}
test('C encoded fixture decodes exact signs, gains, evidence and reason counters',()=>{
 const w=assembled();validateDiagnosticWords(w);const l=decodeDiagnosticWords(w[0]),r=decodeDiagnosticWords(w[1]);
 assert.equal(l.stages[0],1);assert.equal(l.stages[7],.045);assert.equal(l.stages[8],-.03);
 assert.equal(l.startupGain,.5);assert.equal(l.phaseGain,.8);assert.equal(l.amplitudeGain,.5);assert.equal(l.speedGain,.5);
 assert.equal(l.controlSequence,42);assert.equal(l.windowTicks,20);assert.equal(l.counts[0],20);
 assert.equal(r.primary,9);assert.equal(r.counts[9],20);assert.equal(r.stages[7],0);
 assert.equal(l.referenceAmplitude,20);assert.equal(l.amplitude,10.5);assert.equal(l.speed,11.5);
 assert.equal(diagnosticCsvValues(w[0]).length,DIAGNOSTIC_CSV_FIELDS.length);
});
test('diagnostic opt-in is bounded to 5/10Hz and exact supported firmware',()=>{
 const p=encodeTelemetryStartPayload({rateHz:10,channelMask:127,batchNotifications:true,assistDiagnostics:true});
 assert.deepEqual([...p],[10,127,192]);assert.equal(encodeRequest(Opcode.START_TELEMETRY,1,p).length,7);
 assert.throws(()=>encodeTelemetryStartPayload({rateHz:20,channelMask:127,assistDiagnostics:true}));
 assert.throws(()=>encodeRequest(Opcode.START_TELEMETRY,1,Uint8Array.of(20,127,192)));
 assert.equal(supportsAssistDiagnostic({firmware:[0,11,31]}),true);assert.equal(supportsAssistDiagnostic({firmware:[0,11,30]}),false);
 assert.equal(supportsAssistDiagnostic({firmware:[0,11,49]}),false);
 const identity={firmware:[0,11,31],capabilities:0xff7f,strategyId:5,strategyVersion:16};
 assert.equal(supportsAdaptiveBenchActive(identity),true);assert.equal(supportsAdaptiveBenchActive({...identity,strategyVersion:17}),false);
});
test('partial and absent diagnostics remain absent; matching sample is updated only after all16 pages',()=>{
 const a=new TelemetryStreamAccumulator();assert.equal(a.accept(wave()).sample.diagnosticExpected,true);
 for(const p of packets().slice(0,-1))assert.equal(a.acceptDiagnostic(p),null);
 const done=a.acceptDiagnostic(packets().at(-1));assert.ok(done.sample.assistDiagnosticWords);assert.equal(done.isNewSample,false);
 assert.equal(done.sample.timestampMs,1100);assert.equal(a.accept(wave(2)).sample.assistDiagnosticWords,undefined);
 assert.equal(a.acceptDiagnostic({...packets()[0],streamSequence:2}),null);
 a.reset();assert.equal(a.acceptDiagnostic(packets()[0]),null);
});
test('reordered pages work; conflicts, cross-cycle words and broken counter sums fail',()=>{
 const a=new AssistDiagnosticAssembler();let words;for(const p of packets().reverse())words=a.accept(p);assert.ok(words);
 const b=new AssistDiagnosticAssembler(),p=packets()[0];b.accept(p);
 assert.throws(()=>b.accept({...p,words:p.words.map((x,i)=>i?x:x^1)}));
 for(const q of packets())assert.equal(b.accept(q),null);
 const mixed=structuredClone(words);mixed[1][21]++;assert.throws(()=>validateDiagnosticWords(mixed));
 const count=structuredClone(words);count[0][23]++;count[1][23]++;assert.throws(()=>validateDiagnosticWords(count));
 const invalid=structuredClone(words);invalid[0][6]=201;assert.throws(()=>validateDiagnosticWords(invalid));
 assert.throws(()=>parseTelemetryPacket(Uint8Array.from(bytes[0].map((x,i)=>i===3?8:x))));
});
test('mixed notification batches preserve types and legacy telemetry still decodes',()=>{
 const f=new Uint8Array(40);f.set(wave().raw);f.set(bytes[0],20);
 assert.deepEqual(parseTelemetryNotification(f).map(x=>x.kind),['sample','assistDiagnostic']);
 assert.equal(parseTelemetryPacket(wave(1,1,false).raw).diagnosticExpected,undefined);
 const a=new TelemetryStreamAccumulator();a.accept(wave(1,1,false));assert.equal(a.acceptDiagnostic(packets()[0]),null);
});
test('CSV and JSONL replay preserve aligned diagnostic words and missing slots',()=>{
 const a=new TelemetryStreamAccumulator();a.accept(wave());let x;for(const p of packets())x=a.acceptDiagnostic(p);
 const sample=x.sample,missing=a.accept(wave(3)).sample;
 const text=telemetrySamplesToCsv([sample,missing]);assert.match(text,/leftSyncPrimaryReason/);
 const parsed=parseRecordingPlayback(text,'diagnostic.csv');assert.deepEqual(parsed.segments[0].samples[0].assistDiagnosticWords,assembled());
 assert.equal(parsed.segments[0].samples[1].diagnosticExpected,true);assert.equal(parsed.segments[0].samples[1].assistDiagnosticWords,undefined);
 const recorder=new WalkRecorder('test',{info:{firmware:[0,11,31]}},async()=>{});recorder.accept(sample);recorder.accept(missing);
 const json=recordingText(recorder.meta,recorder.samples(),'jsonl');const reread=parseRecordingPlayback(json,'diagnostic.jsonl');
 assert.deepEqual(reread.segments[0].samples[0].assistDiagnosticWords,assembled());
});
test('overflow remains visible, unsupported algorithms are not interpreted as valid zero evidence',()=>{
 const w=assembled();w.forEach(x=>{x[0]|=2048;x[23]=600;});validateDiagnosticWords(w);assert.equal(decodeDiagnosticWords(w[0]).saturated,true);
 w[0][0]&=~1024;assert.equal(decodeDiagnosticWords(w[0]).applicable,false);
});
