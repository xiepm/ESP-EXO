import assert from "node:assert/strict";
import test from "node:test";

import {
  TelemetryChannel,
  parseTelemetryPacket,
} from "../lib/exo-ble-protocol.ts";
import {
  TelemetryStreamAccumulator,
  telemetrySamplesToCsv,
  telemetrySamplesToJsonl,
} from "../lib/exo-telemetry-stream.ts";

function samplePacket(channel, sampleSequence, left, right, streamSequence = 1) {
  const bytes = new Uint8Array(20);
  const view = new DataView(bytes.buffer);
  bytes[0] = 1;
  bytes[1] = 1;
  bytes[2] = channel;
  bytes[3] = 0x5b; // 双侧有效、RUNNING、output_allowed；真实助力保持关闭。
  view.setUint16(4, streamSequence, true);
  view.setUint32(6, sampleSequence, true);
  view.setUint32(10, sampleSequence * 50, true);
  view.setUint16(14, 7, true);
  if (channel === TelemetryChannel.GAIT_PHASE ||
      channel === TelemetryChannel.GAIT_CONFIDENCE) {
    view.setUint16(16, left, true);
    view.setUint16(18, right, true);
  } else {
    view.setInt16(16, left, true);
    view.setInt16(18, right, true);
  }
  const packet = parseTelemetryPacket(bytes);
  assert.equal(packet.kind, "sample");
  return packet;
}

test("combines all channels that share one stream/sample sequence", () => {
  const accumulator = new TelemetryStreamAccumulator();
  const first = accumulator.accept(samplePacket(
    TelemetryChannel.GAIT_PHASE,
    10,
    2500,
    7500,
  ));
  assert.equal(first.isNewSample, true);
  assert.equal(first.sample.leftPhasePercent, 25);

  const second = accumulator.accept(samplePacket(
    TelemetryChannel.ASSIST_SUGGESTION,
    10,
    1000,
    -500,
  ));
  assert.equal(second.isNewSample, false);
  assert.equal(second.sample.leftPhasePercent, 25);
  assert.equal(second.sample.leftAssistSuggestionNm, 1);
  assert.equal(second.sample.rightAssistSuggestionNm, -0.5);
  assert.equal(second.stats.uniqueSampleCount, 1);
  assert.equal(second.stats.packetCount, 2);
});

test("counts forward sample gaps, tolerates stream restart, and detects duplicates", () => {
  const accumulator = new TelemetryStreamAccumulator();
  accumulator.accept(samplePacket(TelemetryChannel.GAIT_PHASE, 1, 0, 0));
  accumulator.accept(samplePacket(TelemetryChannel.GAIT_PHASE, 4, 0, 0));
  const duplicate = accumulator.accept(
    samplePacket(TelemetryChannel.GAIT_PHASE, 4, 0, 0),
  );
  assert.equal(duplicate.stats.webMissingSampleCount, 2);
  assert.equal(duplicate.stats.duplicateChannelCount, 1);

  const restarted = accumulator.accept(
    samplePacket(TelemetryChannel.GAIT_PHASE, 1, 0, 0, 2),
  );
  assert.equal(restarted.stats.webMissingSampleCount, 2);
  assert.equal(restarted.isNewSample, true);
});

test("exports assembled samples as CSV and JSONL", () => {
  const accumulator = new TelemetryStreamAccumulator();
  const point = accumulator.accept(
    samplePacket(TelemetryChannel.GAIT_CONFIDENCE, 3, 8000, 8000),
  ).sample;
  const csv = telemetrySamplesToCsv([point]);
  assert.match(csv, /leftConfidencePercent/);
  assert.match(csv, /80/);
  const jsonl = telemetrySamplesToJsonl([point]);
  assert.deepEqual(JSON.parse(jsonl.trim()).sampleSequence, 3);
});

const {encodeRequest,Opcode,parseTelemetryNotification,encodeTelemetryStartPayload,supportsAdaptiveBenchActive}=await import('../lib/exo-ble-protocol.ts');

test('opt-in batched telemetry preserves legacy start and exact independent channel values',()=>{
 assert.deepEqual([...encodeTelemetryStartPayload({rateHz:10,channelMask:127})],[10,127,0]);
 assert.deepEqual([...encodeTelemetryStartPayload({rateHz:10,channelMask:127,batchNotifications:true})],[10,127,128]);
 assert.deepEqual([...encodeRequest(Opcode.START_TELEMETRY,9,encodeTelemetryStartPayload({rateHz:10,channelMask:127,batchNotifications:true}))],[1,23,9,3,10,127,128]);
 assert.throws(()=>encodeTelemetryStartPayload({rateHz:10,channelMask:0x8001}));
 const raw=new Uint8Array(140);
 [1,2,4,8,16,32,64].forEach((ch,i)=>raw.set(samplePacket(ch,10,1000,2000).raw,i*20));
 const a=new TelemetryStreamAccumulator();let last;
 for(const p of parseTelemetryNotification(raw))last=a.accept(p);
 assert.equal(last.sample.receivedChannelMask,127);
 assert.equal(last.stats.uniqueSampleCount,1);
 assert.equal(last.stats.packetCount,7);
 assert.equal(last.sample.leftPhasePercent,10);
 assert.equal(last.sample.rightConfidencePercent,20);
 assert.equal(last.sample.leftAppliedTorqueNm,1);
 assert.equal(parseTelemetryNotification(raw.slice(0,20)).length,1);
 const offset=new Uint8Array(150);offset.set(raw,5);
 assert.equal(parseTelemetryNotification(new DataView(offset.buffer,5,140)).length,7);
 for(const n of [0,19,21,139,141,160])assert.throws(()=>parseTelemetryNotification(new Uint8Array(n)));
 assert.equal(supportsAdaptiveBenchActive({firmware:[0,11,29],capabilities:0xff7f,strategyId:5,strategyVersion:15,offBodyBench:false}),true);
});

test('three minutes of packed 20Hz traffic retain sample order, exact gaps and bounded assembly',()=>{
 const a=new TelemetryStreamAccumulator();let last;
 for(let seq=1;seq<=3600;seq++) {
  if(seq%100===0)continue;
  const raw=new Uint8Array(140);
  [1,2,4,8,16,32,64].forEach((ch,i)=>raw.set(samplePacket(ch,seq,1000,2000).raw,i*20));
  for(const p of parseTelemetryNotification(raw))last=a.accept(p);
  assert.equal(last.sample.receivedChannelMask,127);
  assert.equal(last.sample.sampleSequence,seq);
 }
 assert.equal(last.stats.uniqueSampleCount,3564);
 assert.equal(last.stats.webMissingSampleCount,35); // final missing frame is unknowable until next arrival
 assert.equal(last.stats.duplicateChannelCount,0);
 assert.equal(last.stats.sentinelMismatchCount,0);
 assert.ok(a.recent.size<=8);
});
