import assert from "node:assert/strict";
import test from "node:test";
import {SCOPE_CHANNELS,WALKING_SCOPE_MASK,SCOPE_BUFFER_SAMPLES,scopeWindow,scopeLatest,scopeRange,
  scopePaths,scopeNearest,scopeReceptionState,scopeX,scopeY,shouldStartScope} from "../lib/exo-scope.ts";
const angle=SCOPE_CHANNELS[0];
function point(seq,time,value=10,extra={}) {return {streamSequence:1,sampleSequence:seq,timestampMs:time,
  receivedChannelMask:1,leftPositionDeg:value,rightPositionDeg:-value,activationEpochLow16:1,
  droppedSincePrevious:false,...extra};}
test("walking default includes both kinematics, phase, confidence and assist without 20Hz overload",()=>{
  assert.equal(WALKING_SCOPE_MASK,0x7f);assert.ok(SCOPE_BUFFER_SAMPLES>=30*20);
});
test("scope uses MCU timestamps, not packet ordinal, and excludes old samples",()=>{
  const p=scopeWindow([point(1,1000),point(2,1050),point(3,1250)],0.21);
  assert.deepEqual(p.map(x=>x.seconds),[-0.2,0]);
  assert.equal(scopeX(0,10),708);assert.equal(scopeX(-10,10),56);
  assert.equal(scopeY(0,[-5,5]),109);
});
test("32bit time wrap remains continuous",()=>{
  const p=scopeWindow([point(1,0xfffffff0),point(2,34)],2);
  assert.deepEqual(p.map(x=>x.seconds),[-0.05,0]);
});
test("stream restart never joins previous session, late same-stream frames do not move origin",()=>{
  const p=scopeWindow([point(50,9000),point(1,100,5,{streamSequence:2}),point(3,300,6,{streamSequence:2}),point(2,200,7,{streamSequence:2})],10);
  assert.deepEqual(p.map(x=>x.sample.sampleSequence),[1,2,3]);assert.equal(p.at(-1).seconds,0);
});
test("reconnecting or rebooting with reused stream id cannot mix previous BLE session",()=>{
  const p=scopeWindow([point(500,80000,30,{webSession:1}),point(1,100,10,{webSession:2}),point(2,200,15,{webSession:2})],30);
  assert.deepEqual(p.map(x=>x.sample.sampleSequence),[1,2]);assert.equal(p.at(-1).seconds,0);
});
test("partial-channel frame preserves latest received reading; explicit invalid clears it",()=>{
  const p=scopeWindow([point(1,100),point(2,200,null,{receivedChannelMask:2})],10);
  assert.equal(scopeLatest(p,angle).sample.leftPositionDeg,10);
  const invalid=scopeWindow([point(1,100),point(2,200,null)],10);
  assert.equal(scopeLatest(invalid,angle).sample.leftPositionDeg,null);
});
test("constant and zero data have visible finite scale; percent axes stay 0..100",()=>{
  const p=scopeWindow([point(1,100,0),point(2,200,0)],10);const r=scopeRange(p,angle,true);
  assert.ok(r[0]<0&&r[1]>0);assert.ok(Number.isFinite(scopeY(0,r)));
  assert.deepEqual(scopeRange(p,SCOPE_CHANNELS[2],true),[0,100]);
  assert.deepEqual(scopeRange(p,angle,false),[-30,60]);
});
test("missing, invalid and unselected channel frames break the line rather than bridge",()=>{
  const p=scopeWindow([point(1,100),point(2,200,null),point(3,300),point(5,500),point(6,600,null,{receivedChannelMask:2}),point(7,700)],10);
  assert.equal(scopePaths(p,angle,"left",10,[-30,60],10).length,4);
  assert.equal(scopePaths(p,SCOPE_CHANNELS[1],"left",10,[-120,120],10).length,0);
});
test("clock gap and activation epoch break paths",()=>{
  for(const items of [ [point(1,100),point(2,1500)], [point(1,100),point(2,200,10,{activationEpochLow16:2})] ])
    assert.equal(scopePaths(scopeWindow(items,10),angle,"left",10,[-30,60],10).length,2);
});
test("cursor reads nearest real sample and never interpolates across a long gap",()=>{
  const p=scopeWindow([point(1,100),point(2,200),point(3,9000)],10);
  assert.equal(scopeNearest(p,angle,-8.8,10).sample.sampleSequence,2);
  assert.equal(scopeNearest(p,angle,-4,10),null);
});
test("NaN and Infinity never enter an SVG path",()=>{
  const p=scopeWindow([point(1,100,NaN),point(2,200,Infinity),point(3,300,0)],10);
  const paths=scopePaths(p,angle,"left",10,scopeRange(p,angle,true),10);
  assert.equal(paths.length,1);assert.doesNotMatch(paths.join(),/NaN|Infinity/);
});
test("empty, stopped, disconnected and stale streams cannot claim LIVE",()=>{
  assert.equal(scopeReceptionState(true,true,null,5000),"waiting");
  assert.equal(scopeReceptionState(true,true,3000,5000),"stale");
  assert.equal(scopeReceptionState(true,true,4999,5000),"live");
  assert.equal(scopeReceptionState(false,true,4999,5000),"disconnected");
  assert.equal(scopeReceptionState(true,false,4999,5000),"stopped");
  assert.deepEqual(scopeWindow([],10),[]);
});
test("automatic acquisition requires a verified ready session, respects stop, and tries only once",()=>{
  const ready={livePanel:true,connected:true,ready:true,compatible:true,automatic:true,streaming:false,
    busy:false,session:2,attempted:null};
  assert.equal(shouldStartScope(ready),true);
  for(const property of ["livePanel","connected","ready","compatible","automatic"])
    assert.equal(shouldStartScope({...ready,[property]:false}),false);
  for(const change of [{streaming:null},{streaming:true},{busy:true},{attempted:2}])
    assert.equal(shouldStartScope({...ready,...change}),false);
  assert.equal(shouldStartScope({...ready,session:3,attempted:2}),true);
});

test("auxiliary packet loss never erases consecutive measured samples; true channel gaps still break",()=>{
 const samples=Array.from({length:41},(_,i)=>point(i+1,i*100,Math.sin(i/5)*20,{droppedSincePrevious:true}));
 const continuous=scopePaths(scopeWindow(samples,10),angle,"left",10,[-30,60],10);
 assert.equal(continuous.length,1);assert.equal((continuous[0].match(/ L/g)||[]).length,40);
 samples[20]={...samples[20],leftPositionDeg:null};
 assert.equal(scopePaths(scopeWindow(samples,10),angle,"left",10,[-30,60],10).length,2);
 samples.splice(30,1);
 assert.equal(scopePaths(scopeWindow(samples,10),angle,"left",10,[-30,60],10).length,3);
});

test('recorded 31.31/31.41 phase fragment consists of actual samples, not interpolated points',async()=>{
 const {readFileSync}=await import('node:fs');
 const {internalPhaseStatus,scopeResetMarkers,scopeValue}=await import('../lib/exo-scope.ts');
 const rows=JSON.parse(readFileSync(new URL('./fixtures/phase-gap-083221.json',import.meta.url),'utf8'));
 const points=scopeWindow(rows,10),channel=SCOPE_CHANNELS.find(c=>c.traceKind==='prediction');
 const a=rows.find(s=>s.sampleSequence===378),b=rows.find(s=>s.sampleSequence===379),reset=rows.find(s=>s.sampleSequence===380);
 assert.equal(scopeValue(a,channel,'left'),2.38);assert.equal(internalPhaseStatus(a,'left').confirmed,false);
 assert.equal(scopeValue(b,channel,'left'),11.78);assert.equal(internalPhaseStatus(b,'left').confirmed,true);
 assert.equal(scopeValue(reset,channel,'left'),null);
 assert.equal(internalPhaseStatus(reset,'left').label,'复位后重捕获');
 const confirmed=scopePaths(points,channel,'left',10,[0,100],10,'confirmed');
 const pending=scopePaths(points,channel,'left',10,[0,100],10,'unconfirmed');
 assert.equal(confirmed.length,2);assert.equal(pending.length,1);
 // No line joins the waiting point to confirmed/reacquiring state; real singletons render as dots in UI.
 assert.ok([...confirmed,...pending].every(p=>!p.includes(' L')));
 const markers=scopeResetMarkers(points,10).filter(m=>m.side===0);
 assert.equal(markers.length,1);assert.equal(markers[0].reason,'源采样间隔超过阈值');
 assert.ok(Math.abs(markers[0].seconds-(-.47))<1e-6); // reset at31.43, last frame31.90
});
test('current core validity wins over window history; permission remains independent',async()=>{
 const {internalPhaseStatus,scopeResetMarkers}=await import('../lib/exo-scope.ts');
 const sample=point(1,100,{},{phaseCore:{flags:17,leftPhasePercent:11,rightPhasePercent:null},phaseDynamics:[{state:2,cycleWait:true,softTimeout:true},null]});
 assert.equal(internalPhaseStatus(sample,'left').confirmed,true);
 assert.equal(internalPhaseStatus({...sample,phaseCore:{...sample.phaseCore,flags:1}},'left').confirmed,false);
 const r={flags:64,count:1,resetMs:90,estimatorReasons:1,observationReasons:4096};
 assert.equal(scopeResetMarkers(scopeWindow([{...sample,resetSummary:[r,null],resetSummaryConflictMask:1}],10),10).length,0);
 assert.equal(scopeResetMarkers(scopeWindow([{...sample,resetSummary:[{...r,resetMs:200},null]}],10),10).length,0);
});
