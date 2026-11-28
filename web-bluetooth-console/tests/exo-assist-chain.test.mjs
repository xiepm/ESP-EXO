import test from 'node:test';
import assert from 'node:assert/strict';
import {assembleAssistChain,chainRequest,chainReasons,supportsAssistChain} from '../lib/exo-assist-chain.ts';
import {encodeRequest,parseResponse,Opcode} from '../lib/exo-ble-protocol.ts';
function frame(page,words,token=17,side=0){const f=new Uint8Array(20),v=new DataView(f.buffer);f.set([1,0xaa,9,16,side,page]);v.setUint16(6,token,true);words.forEach((x,i)=>v.setUint16(8+i*2,x,true));return f;}
const fixture=()=>[
 [1000,1,10,1023,2,0], [9000,8000,8000,1000,1000,1100],
 [5000,8000,2500,1000,1000,500], [400,100,100,90,0,0], [45,45,65506,42,0,1]
].map((w,i)=>parseResponse(frame(i,w)));
test('strict version and read-only request bounds',()=>{
 assert.equal(supportsAssistChain({firmware:[0,11,30]}),true);assert.equal(supportsAssistChain({firmware:[0,11,29]}),false);
 assert.deepEqual([...encodeRequest(Opcode.GET_ASSIST_CHAIN,8,chainRequest(1,0))],[1,42,8,4,1,0,0,0]);
 assert.throws(()=>chainRequest(0,1,0));assert.throws(()=>chainRequest(1,0,1));assert.throws(()=>chainRequest(2,0));
 assert.throws(()=>encodeRequest(Opcode.GET_ASSIST_CHAIN,8,Uint8Array.of(0,5,1,0)));
});
test('assemble same-cycle stages, signs, final availability',()=>{
 const c=assembleAssistChain(fixture(),'2026-11-22T00:00:00Z');
 assert.equal(c.deviceTimeMs,66536);assert.equal(c.sequence,42);assert.equal(c.rawNm,1);
 assert.equal(c.startupNm,.5);assert.equal(c.phaseQuality,.8);assert.equal(c.totalGain,.1);
 assert.equal(c.finalNm,-.03);assert.equal(c.appliedNm,.045);
 const p=fixture();p[4]=parseResponse(frame(4,[32768,32768,32768,42,0,1]));
 const unavailable=assembleAssistChain(p);assert.equal(unavailable.appliedNm,null);assert.equal(unavailable.suggestionNm,null);
});
test('never combine partial, reordered or mixed-token/side snapshots',()=>{
 const p=fixture();assert.throws(()=>assembleAssistChain(p.slice(0,4)));
 assert.throws(()=>assembleAssistChain([p[0],p[2],p[1],p[3],p[4]]));
 assert.throws(()=>assembleAssistChain(p.map((v,i)=>i===3?{...v,token:18}:v)));
 assert.throws(()=>assembleAssistChain(p.map((v,i)=>i===3?{...v,side:1}:v)));
});
test('invalid phase is absent, low quality is not a Bluetooth diagnosis',()=>{
 const p=fixture();p[1]=parseResponse(frame(1,[65535,65535,65535,1000,1000,1200]));
 assert.equal(assembleAssistChain(p).phaseQuality,null);
 const c=assembleAssistChain(fixture());const reasons=chainReasons(c).join(';');
 assert.match(reasons,/等待下一峰值/);assert.match(reasons,/运动幅度或速度/);assert.doesNotMatch(reasons,/蓝牙/);
 assert.throws(()=>parseResponse(frame(2,[10001,0,0,0,0,0])));
 assert.throws(()=>parseResponse(frame(0,[0,0,0,2048,0,0])));
});
import {supportsAdaptiveBenchActive} from '../lib/exo-ble-protocol.ts';
import {assessDeviceCompatibility} from '../lib/exo-device-compatibility.ts';
import {gaitOriginForFirmware} from '../lib/exo-gait-convention.ts';
import {recordingText} from '../lib/exo-walk-recording.ts';
test('release identity, strategy and coordinate are explicitly paired',()=>{
 const id={firmware:[0,11,30],capabilities:0xff7f,strategyId:5,strategyVersion:16,offBodyBench:false};
 assert.equal(supportsAdaptiveBenchActive(id),true);assert.equal(supportsAdaptiveBenchActive({...id,strategyVersion:15}),false);
 assert.equal(supportsAdaptiveBenchActive({...id,firmware:[0,11,49]}),false);
 assert.equal(assessDeviceCompatibility({...id,protocolMinVersion:1,protocolMaxVersion:1,maxFrameSize:20}).accepted,true);
 assert.equal(gaitOriginForFirmware(id.firmware),3);
});
test('CSV persists diagnostic device and host times; never backfills future reads',()=>{
 const c=assembleAssistChain(fixture(),'2026-11-22T00:00:01Z');
 const sample={webSession:1,streamSequence:1,sampleSequence:1,timestampMs:100,
  receivedIsoTime:'2026-11-22T00:00:00Z',receivedChannelMask:0,outputAllowed:false,realOutputEnabled:false,systemState:1,droppedSincePrevious:false,activationEpochLow16:1};
 const meta={id:'chain',startedAt:sample.receivedIsoTime,context:{},events:[{hostTime:c.readHostTime,type:'device_state',value:{assistChains:[c,null]}}]};
 const lines=recordingText(meta,[sample,{...sample,sampleSequence:2,receivedIsoTime:'2026-11-22T00:00:02Z'}],'csv').trim().split(/\r?\n/);
 const cols=lines[0].split(','),index=cols.indexOf('leftChainDeviceTimeMs');
 assert.ok(index>0);assert.equal(lines[1].split(',')[index],'');assert.equal(lines[2].split(',')[index],'"66536"');
 assert.equal(lines[2].split(',')[cols.indexOf('leftFinalNm')],'"-0.03"');
 assert.equal(lines[2].split(',')[cols.indexOf('rightFinalNm')],'');
});
test('bypassed confidence is observational, not a torque reduction reason',()=>{
 const c=assembleAssistChain(fixture());
 const bypass={...c,phaseQuality:0,predictionQuality:0,phaseGain:1,qualityNm:c.startupNm};
 assert.doesNotMatch(chainReasons(bypass).join(';'),/质量降低/);
 assert.match(chainReasons(c).join(';'),/质量降低/);
 assert.match(chainReasons({...bypass,flags:bypass.flags&~2,motionState:3}).join(';'),/等待有效相位/);
});
