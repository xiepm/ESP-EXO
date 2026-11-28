import test from 'node:test';
import assert from 'node:assert/strict';
import {TelemetryWatchdog} from '../lib/exo-telemetry-watchdog.ts';
test('missing first frame and silent streams get two bounded attempts',()=>{
 const w=new TelemetryWatchdog();w.start(1000);
 assert.equal(w.claim(3999),false);assert.equal(w.claim(4000),true);
 w.start(4100,true);assert.equal(w.claim(7099),false);assert.equal(w.claim(7100),true);
 w.start(7200,true);assert.equal(w.claim(10200),false);assert.equal(w.stalled(10200),true);
});
test('only advancing waveforms renew freshness; sequence wrap and reorder are handled',()=>{
 const w=new TelemetryWatchdog();w.start(0);
 assert.equal(w.receive(1,0xffffffff,10),true);assert.equal(w.receive(1,0,100),true);
 assert.equal(w.receive(1,0,2000),false);assert.equal(w.receive(1,0xffffffff,2200),false);
 assert.equal(w.claim(3100),true);
});
test('manual stop cannot be undone by a late streaming status',()=>{
 const w=new TelemetryWatchdog();w.start(0);w.stop();w.observeStreaming(10);
 assert.equal(w.claim(10000),false);w.start(11000);assert.equal(w.claim(14000),true);
});
test('five seconds of continuous frames restore retry budget, isolated frames do not',()=>{
 const w=new TelemetryWatchdog();w.start(0);w.claim(3000);w.start(3000,true);
 w.receive(1,1,3200);assert.equal(w.attempts,1);w.receive(1,2,5000);
 for(let i=3;i<54;i++)w.receive(1,i,5000+(i-2)*100);
 assert.equal(w.attempts,0);
});
