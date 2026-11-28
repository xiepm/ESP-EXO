import assert from "node:assert/strict";
import test from "node:test";
import { Opcode, parseResponse } from "../lib/exo-ble-protocol.ts";
import { enqueueBleOperation, readWithBusyRetry, responseOfKind } from "../lib/exo-ble-transport.ts";

const ack = (opcode, result, id = 1) => parseResponse(Uint8Array.of(1, opcode | 0x80, id, 4, result, 1, 0, 0));
const standing = () => parseResponse(Uint8Array.of(
  1, 0x86, 3, 16, 1, 1, 0, 0, 4, 0, 255, 255, 255, 255, 255, 255, 0, 0, 10, 0,
));
const deferred = () => { let resolve; const promise = new Promise(r => { resolve = r; }); return {promise, resolve}; };

test("standing gait reports zero confidence with no phase, while legacy missing confidence stays null", () => {
  const status = responseOfKind(standing(), "gaitStatus");
  assert.equal(status.confidencePercent, 0);
  assert.equal(status.leftPhase01, null);
  assert.equal(status.rightPhase01, null);
  assert.equal(status.cadenceSpm, null);
  assert.equal(status.decodedGaitFlags.overallValid, false);
  const bytes = status.raw.slice(); bytes[16] = bytes[17] = 255;
  assert.equal(parseResponse(bytes).confidencePercent, null);
});

test("GET_GAIT error reports firmware result, opcode and request ID instead of a type mismatch", () => {
  assert.throws(() => responseOfKind(ack(Opcode.GET_GAIT_STATUS, 0x13, 37), "gaitStatus"),
    /INTERNAL_ERROR.*0x13.*opcode=0x06.*request_id=37.*固件/);
});

test("BUSY and NOT_READY reads use a new transaction with bounded backoff", async () => {
  const replies = [ack(Opcode.GET_GAIT_STATUS, 0x11, 1), ack(Opcode.GET_GAIT_STATUS, 0x10, 2), standing()];
  const delays = [], ids = [];
  const result = await readWithBusyRetry(Opcode.GET_GAIT_STATUS, async () => {
    const reply = replies.shift(); ids.push(reply.requestId); return reply;
  }, () => {}, () => {}, async delay => { delays.push(delay); });
  assert.equal(result.kind, "gaitStatus");
  assert.deepEqual(ids, [1, 2, 3]);
  assert.deepEqual(delays, [150, 300]);
});

test("persistent BUSY stops after three reads; internal/protocol errors and control commands do not retry", async () => {
  for (const [opcode, result, expected] of [
    [Opcode.GET_GAIT_STATUS, 0x11, 3], [Opcode.GET_GAIT_STATUS, 0x13, 1],
    [Opcode.GET_INFO, 0x22, 1], [Opcode.START, 0x11, 1], [Opcode.CAPTURE_ZERO, 0x10, 1],
    [Opcode.SET_CONTROL_CONFIG, 0x11, 1], [Opcode.STOP, 0x11, 1],
  ]) {
    let calls = 0;
    await readWithBusyRetry(opcode, async () => { calls++; return ack(opcode, result); },
      () => {}, () => {}, async () => {});
    assert.equal(calls, expected);
  }
});

test("disconnect or STOP during backoff prevents the next read", async () => {
  let current = true, calls = 0;
  await assert.rejects(readWithBusyRetry(Opcode.GET_INFO, async () => {
    calls++; return ack(Opcode.GET_INFO, 0x11);
  }, () => { if (!current) throw Error("cancelled"); }, () => {}, async () => { current = false; }), /cancelled/);
  assert.equal(calls, 1);
});

test("queued writes stay serial and a cancelled pending write never reaches GATT", async () => {
  const held = deferred(); const sent = []; let active = true;
  const first = enqueueBleOperation(Promise.resolve(), () => {}, async () => { sent.push("first"); await held.promise; });
  const cancelled = enqueueBleOperation(first, () => { if (!active) throw Error("STOP"); }, async () => { sent.push("cancelled"); });
  const rejection = assert.rejects(cancelled, /STOP/);
  const stop = enqueueBleOperation(cancelled, () => {}, async () => { sent.push("STOP"); });
  await Promise.resolve(); await Promise.resolve();
  assert.deepEqual(sent, ["first"]);
  active = false; held.resolve();
  await Promise.all([rejection, stop]);
  assert.deepEqual(sent, ["first", "STOP"]);
});

test("queued transactions from an old connection never execute after reconnect", async () => {
  const held = deferred(); let generation = 1, writes = 0;
  const queued = enqueueBleOperation(held.promise, () => {
    if (generation !== 1) throw Error("old session");
  }, async () => { writes++; });
  const rejected = assert.rejects(queued, /old session/);
  generation = 2; held.resolve(); await rejected;
  await enqueueBleOperation(queued, () => {}, async () => { writes++; });
  assert.equal(writes, 1);
});
