import test from 'node:test';
import assert from 'node:assert/strict';
import {TelemetryCaptureBuffer} from '../lib/exo-telemetry-buffer.ts';
const sample=(n,extra={})=>({webSession:1,streamSequence:1,sampleSequence:n,timestampMs:n*100,...extra});
test('10000-slot buffer keeps advancing for an hour and snapshots stay immutable',()=>{
 const b=new TelemetryCaptureBuffer(10000);
 for(let i=1;i<=9999;i++)b.accept(sample(i),true);
 const before=b.recent(2);
 for(let i=10000;i<=36000;i++)b.accept(sample(i),true);
 assert.equal(b.length,10000);
 assert.deepEqual(b.recent(2).map(x=>x.sampleSequence),[35999,36000]);
 assert.equal(b.recent()[0].sampleSequence,26001);
 assert.deepEqual(before.map(x=>x.sampleSequence),[9998,9999]);
 assert.equal(b.recent(640).length,640);
 b.clear();assert.equal(b.length,0);assert.deepEqual(b.recent(),[]);
 b.accept(sample(1,{webSession:2}),true);assert.equal(b.recent()[0].webSession,2);
});
test('late channel updates merge across wrap without changing order or reconnect data',()=>{
 const b=new TelemetryCaptureBuffer(10);
 for(let i=1;i<=13;i++)b.accept(sample(i),true);
 b.accept(sample(9,{leftAppliedTorqueNm:1}),false);
 b.accept(sample(13,{leftAppliedTorqueNm:2}),false);
 b.accept(sample(13,{webSession:0,leftAppliedTorqueNm:99}),false);
 b.accept(sample(13,{timestampMs:0,leftAppliedTorqueNm:99}),false);
 b.accept(sample(1,{leftAppliedTorqueNm:99}),false);
 assert.deepEqual(b.recent().map(x=>x.sampleSequence),[4,5,6,7,8,9,10,11,12,13]);
 assert.equal(b.recent()[5].leftAppliedTorqueNm,1);
 assert.equal(b.recent(1)[0].leftAppliedTorqueNm,2);
});
