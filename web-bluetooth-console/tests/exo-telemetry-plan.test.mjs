import test from 'node:test';
import assert from 'node:assert/strict';
import {telemetryPlan,canFallbackTelemetry} from '../lib/exo-telemetry-plan.ts';
import {encodeTelemetryStartPayload} from '../lib/exo-ble-protocol.ts';
const full={rateHz:10,channelMask:127,batchNotifications:true,phaseTrace:true,
 auxiliaryAfo:true,observationPhases:true,assistDiagnostics:false};
test('recovery removes optional AFO pages then uses basic 20-byte notifications at 5 Hz',()=>{
 const masks=[0xb87f,0xb07f,0x007f];
 for(let level=0;level<3;level++) {
  const plan=telemetryPlan(full,level),bytes=encodeTelemetryStartPayload(plan);
  assert.equal(bytes[0],level===2?5:10);
  assert.equal(bytes[1]+256*bytes[2],masks[level]);
 }
 assert.equal(full.auxiliaryAfo,true);
 assert.equal(telemetryPlan({...full,channelMask:3},2).channelMask,3);
});
test('only explicit optional-feature rejection permits immediate basic fallback',()=>{
 assert.equal(canFallbackTelemetry(0x24,0),true);
 assert.equal(canFallbackTelemetry(0x10,1),true);
 for(const result of [0,1,0x22,0x23,0xff])assert.equal(canFallbackTelemetry(result,0),false);
 assert.equal(canFallbackTelemetry(0x24,2),false);
});
