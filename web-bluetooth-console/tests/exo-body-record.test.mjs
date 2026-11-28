import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {BODY_CHANNELS,bodyCrc,bodyUs,bodyFloat,parseBodyMeta,parseBodyFrame,appendBodyFrame,bodyJsonl,bodyCsv,parseBodyFile,bodyPaths,bodyValue} from '../lib/exo-body-record.ts';
import {BodyUsbReader} from '../lib/exo-body-usb.ts';
const [metaLine,line]=readFileSync(new URL('./fixtures/body-wire-v1.txt',import.meta.url),'utf8').trim().split('\n');
const meta=parseBodyMeta(metaLine),fixture=parseBodyFrame(line,meta);
function frame(id=1,modify=()=>{}){const bytes=Uint8Array.from(fixture.hex.match(/../g),x=>parseInt(x,16)),v=new DataView(bytes.buffer);
 v.setUint32(8,id,true);v.setUint32(12,id,true);v.setUint32(20,1000000+id*10000,true);v.setUint32(44,995000+id*10000,true);v.setUint32(60,id,true);modify(v);
 const hex=Buffer.from(bytes).toString('hex'),crc=bodyCrc(bytes).toString(16).padStart(8,'0');return parseBodyFrame(`BODY,1,1,${id},${hex},${crc}`,meta);}
const bundle=()=>({schema:'exo-body-v1',meta,frames:[],issues:[]});
test('actual C fixture, 64-bit event identity and invalid AFO reference survive',()=>{assert.equal(bodyUs(fixture.words,138),'9007199254740993');assert.equal(bodyFloat(fixture,127),null);assert.equal(bodyValue(fixture,BODY_CHANNELS.at(-1),0),null);assert.equal(bodyValue(fixture,BODY_CHANNELS.find(c=>c.key==='phase3'),0),40.00000059604645);});
test('CRC, header/session and malformed identity are rejected',()=>{assert.throws(()=>parseBodyFrame(line.slice(0,-1)+'0',meta),/CRC/);assert.throws(()=>parseBodyFrame(line,{...meta,session:2}),/身份/);assert.throws(()=>parseBodyMeta(metaLine.replace('192','191')));});
test('same-file JSONL playback preserves full wire, gaps, firmware and phases',()=>{const b=bundle();appendBodyFrame(b,frame());appendBodyFrame(b,frame(4));const replay=parseBodyFile(bodyJsonl(b));assert.deepEqual(replay.frames.map(f=>f.hex),b.frames.map(f=>f.hex));assert.equal(replay.meta.elfSha256,meta.elfSha256);assert.match(replay.issues[0],/2–3/);assert.match(bodyCsv(replay),/phase4/);assert.match(bodyCsv(replay),/wire_hex/);});
test('duplicates deduplicate; conflicts, backwards time, reboot or mixed sessions reject',()=>{const b=bundle(),f=frame();assert.ok(appendBodyFrame(b,f));assert.equal(appendBodyFrame(b,f),false);assert.throws(()=>appendBodyFrame(b,frame(1,v=>v.setFloat32(144,5,true))),/冲突/);assert.throws(()=>appendBodyFrame(b,frame(2,v=>v.setUint32(20,100,true))),/时钟/);assert.throws(()=>parseBodyFile(bodyJsonl(b)+'ESP-ROM:esp32s3\n'),/重启/);assert.throws(()=>parseBodyFile(bodyJsonl(b)+metaLine.replace(',123,',',124,')),/多个/);});
test('invalid, missing, epoch changes break paths; repeated sources are not invented',()=>{const c=BODY_CHANNELS[0],a=frame(1),b=frame(2),d=frame(3);const end=d.us;
 assert.equal(bodyPaths([a,b,d],c,0,end,10,[-2,2]).length,1);
 assert.equal(bodyPaths([a,d],c,0,end,10,[-2,2]).length,2);
 const invalid=frame(2,v=>v.setUint32(36,0,true));assert.equal(bodyPaths([a,invalid,d],c,0,end,10,[-2,2]).length,2);
 const epoch=frame(2,v=>v.setUint32(64,2,true));assert.equal(bodyPaths([a,epoch,d],c,0,end,10,[-2,2]).length,3);
 const repeat=frame(2,v=>{v.setUint32(44,a.words[11],true);v.setUint32(60,a.words[15],true);});assert.equal((bodyPaths([a,repeat,d],c,0,end,10,[-2,2])[0].match(/L/g)??[]).length,1);
});
test('phase wraps and invalid final/hip cannot draw as valid',()=>{const c=BODY_CHANNELS.find(c=>c.key==='phase3');const a=frame(1,v=>v.setFloat32(117*4,.95,true)),b=frame(2,v=>v.setFloat32(117*4,.05,true));assert.equal(bodyPaths([a,b],c,0,b.us,10,[0,100]).length,2);assert.equal(bodyValue(frame(2,v=>v.setUint32(120*4,0,true)),c,0),null);assert.equal(bodyValue(fixture,BODY_CHANNELS.find(c=>c.key==='hip'),0),null);});
class Port {
 writes=[];cursor=0;closed=false;active=false;metaBoot='123';endFault=false;badCrc=false;preexisting=false;running=false;
 constructor(){this.readable=new ReadableStream({start:c=>{this.controller=c;}});this.writable=new WritableStream({write:bytes=>{const cmd=new TextDecoder().decode(bytes).trim();this.writes.push(cmd);let reply='';
 if(cmd==='system_status')reply=`Run requested: ${this.running?'yes':'no'}\nOutput allowed: no\n`;
 else if(cmd==='body_record status')reply=this.metadata(this.preexisting?true:false,0)+'\n';
 else if(cmd==='body_record start'){this.active=true;reply=this.metadata(true,1)+'\n';}
 else if(cmd==='body_record stop'){this.active=false;reply=this.metadata(false,1)+'\n';}
 else if(/^body_record 1:\d+$/.test(cmd)){const at=Number(cmd.split(':')[1]);let rows=[];if(at<3){for(let n=at+1;n<=3;n++)rows.push(frame(n).raw);this.cursor=3;}if(this.badCrc&&rows.length)rows[0]=rows[0].slice(0,-8)+'00000000';reply=rows.join('\n')+'\n'+`BODYEND,1,1,${this.endFault?0:this.cursor},3,${rows.length},0\n`;}
 else throw Error('Unexpected command '+cmd);
 // Force fragmented serial lines and multiple frames per read.
 const encoded=new TextEncoder().encode(reply);this.controller.enqueue(encoded.slice(0,19));this.controller.enqueue(encoded.slice(19));}});}
 metadata(enabled,session){return `BODYMETA,1,${this.metaBoot},0.11.42,${'a'.repeat(64)},${session},192,32,${enabled?1:0},${this.cursor?1:0},${this.cursor},0`;}
 getInfo(){return {usbVendorId:0x303a,usbProductId:0x1001};}async open(){}async setSignals(s){this.signals=s;}async close(){this.closed=true;}
}
const delay=ms=>new Promise(r=>setTimeout(r,ms));
test('mock USB handshake, fragmented frames, bounded polling, stop/drain; no motor commands',async()=>{const port=new Port(),rows=[],errors=[];const r=new BodyUsbReader(port,f=>rows.push(f),e=>errors.push(e),123);await r.connect();r.start();await delay(80);await r.disconnect();assert.equal(rows.length,3);assert.deepEqual(errors,[]);assert.ok(port.closed);assert.deepEqual(port.signals,{dataTerminalReady:false,requestToSend:false});assert.ok(port.writes.includes('body_record stop'));assert.ok(port.writes.every(c=>c==='system_status'||/^body_record (status|start|stop|1:\d+)$/.test(c)));});
test('different device, running output, existing recorder rejected before start',async()=>{for(const kind of ['identity','running','existing']){const p=new Port();if(kind==='identity')p.metaBoot='999';if(kind==='running')p.running=true;if(kind==='existing')p.preexisting=true;const r=new BodyUsbReader(p,()=>{},()=>{},123);await assert.rejects(r.connect());assert.ok(p.closed);assert.ok(!p.writes.includes('body_record start'));}});
test('corrupt USB frame fails instead of filling phase/IMU data',async()=>{const p=new Port();p.badCrc=true;const rows=[],errors=[];const r=new BodyUsbReader(p,f=>rows.push(f),e=>errors.push(e));await r.connect();r.start();await delay(50);await r.disconnect().catch(()=>{});assert.equal(rows.length,0);assert.match(errors.join(' '),/CRC/);});

test('CSV preserves wire identity and can replay; a pre-start status in raw log is allowed',()=>{const b=bundle();appendBodyFrame(b,frame());appendBodyFrame(b,frame(2));assert.deepEqual(parseBodyFile(bodyCsv(b)).frames.map(f=>f.hex),b.frames.map(f=>f.hex));const status=metaLine.replace(',1,192,32,',',0,192,32,');assert.equal(parseBodyFile(status+'\n'+metaLine+'\n'+frame().raw).frames.length,1);assert.throws(()=>parseBodyFile(bodyCsv(b).replace(/,[^,]*$/,'INVALID')));});

test('device reboot during recording aborts and does not issue a stop to the new boot',async()=>{const p=new Port(),errors=[];const r=new BodyUsbReader(p,()=>{},e=>errors.push(e));await r.connect();r.start();await delay(40);p.controller.enqueue(new TextEncoder().encode('ESP-ROM:esp32s3\n'));await delay(20);await r.disconnect();assert.match(errors.join(' '),/重启/);assert.ok(!p.writes.includes('body_record stop'));});

test('USB attitude uses recorded quaternion, calibration epoch and validity, not a new integration',()=>{
 const c=BODY_CHANNELS.find(c=>c.key==='attitude');
 const attitude=(id,epoch=1,valid=true)=>frame(id,v=>{
  v.setUint32(36,valid?7:3,true);v.setUint32(25*4,epoch,true);v.setUint32(26*4,id,true);
  v.setUint32(28*4,3,true);v.setUint32(29*4,995000+id*10000,true);
  const a=Math.PI/6;[Math.cos(a),0,0,Math.sin(a)].forEach((q,i)=>v.setFloat32((45+i)*4,q,true));
 });
 const a=attitude(1),b=attitude(2),d=attitude(3,2);
 assert.ok(Math.abs(bodyValue(a,c,2)-60)<.00001);
 assert.equal(bodyValue(attitude(1,1,false),c,2),null);
 assert.equal(bodyPaths([a,b,d],c,2,d.us,10,[-180,180]).length,2);
 const invalid=attitude(1);invalid.words[45]=0;assert.equal(bodyValue(invalid,c,0),null);
 const reloaded=parseBodyFile(bodyCsv({schema:'exo-body-v1',meta,frames:[a,b],issues:[]}));
 assert.equal(bodyValue(reloaded.frames[0],c,2),bodyValue(a,c,2));
});
