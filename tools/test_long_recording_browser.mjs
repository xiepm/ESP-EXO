/** Isolated simulated BLE browser test. Never uses real hardware. */
import assert from 'node:assert/strict';
import {readFile,writeFile,mkdir} from 'node:fs/promises';
import {chromium} from '/home/xpm/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright/index.mjs';
import {parseRecordingPlayback} from '../web-bluetooth-console/lib/exo-recording-playback.ts';
const out=process.env.EXO_TEST_OUTPUT??'output/web-long-recording-0.11.35-fix1/baseline';
await mkdir(out,{recursive:true});
const seconds=Number(process.env.EXO_TEST_SECONDS??1250);
const frames=JSON.parse(await readFile('web-bluetooth-console/tests/fixtures/assist-diagnostic-0.11.31.json','utf8'));
const healthFrames=JSON.parse(await readFile('web-bluetooth-console/tests/fixtures/control-health-0.11.33.json','utf8'));
const payloads={
 1:[1,1,0,11,35,127,255,20,1,0,0,0],2:[1,0,1,0,0,0,0,0,0,0],
 3:[0,63,1,0,0,0,0,0,0,0,0,1,0],4:[5,0,0,0,1],5:Array(15).fill(0),
 6:[1,1,0,3,4,128,255,255,255,255,255,255,0,0,10,0],
 7:[1,5,0,0x10,5,16,0,0,0,1,0,7,0,0,0,0],
 9:[0,1,32,1,3,0,0,0,0,128,0,0,0,128,255,255],
 10:[1,1,244,1,0,0,152,58],11:[2,1,232,3,0,0,0,0,0,0,7,0],
 27:[1,3,0,0,0,0,0,0,0,0,0,0,0,0,7,7],
 30:[0,1,32,1,0,1,0,0,0,0,0,128,0,0,0,128],
 32:[1,0,200,0,88,2,44,1,150,0,220,5,144,1,184,11],
 34:[1,0,32,3,184,11,244,1],36:[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],
 39:[0,0,255,255,0,0,0,0,0,0,0,0,0,0,0,0]
};

const browser=await chromium.launch({executablePath:'/usr/bin/google-chrome',headless:true,args:['--no-sandbox']});
const page=await browser.newPage({viewport:{width:1440,height:1100}}),errors=[];
page.on('pageerror',e=>errors.push(e.message));
try {
 await page.clock.install();
 await page.addInitScript(({payloads})=>{
  window.testBle={writes:[],stream:false,mask:123,rate:10};
  window.saveStats={count:0,commits:0,eventWrites:0,maxSessionBytes:0};
  const put=IDBObjectStore.prototype.put;
  IDBObjectStore.prototype.put=function(value,...args){
   if(this.name==='sessions'){
    window.saveStats.maxSessionBytes=Math.max(window.saveStats.maxSessionBytes,JSON.stringify(value).length);
    const count=value.count;
    this.transaction.addEventListener('complete',()=>{window.saveStats.count=count;window.saveStats.commits++;},{once:true});
   }
   if(this.name==='events')window.saveStats.eventWrites++;
   return put.call(this,value,...args);
  };
  class C extends EventTarget {
   async startNotifications(){return this;}async stopNotifications(){return this;}
   async writeValueWithResponse(buffer){
    const r=[...new Uint8Array(buffer)];window.testBle.writes.push(r);const op=r[1],id=r[2];let p;
    if(payloads[op]){p=[...payloads[op]];if([3,5,9,30,36,39].includes(op))p[0]=r[4];}
    else if(op===23){Object.assign(window.testBle,{stream:true,mask:r[5],rate:r[4]});p=[0,1,0,0];}
    else if(op===24){window.testBle.stream=false;p=[0,1,0,0];}
    else if(op===8){p=[window.testBle.stream?1:0,window.testBle.rate,window.testBle.mask,0,1,0,0,0,0,0,0,0,0,0,0,32];}
    else throw new Error('Unexpected hardware command '+op);
    const reply=Uint8Array.of(1,op|128,id,p.length,...p);response.value=new DataView(reply.buffer);response.dispatchEvent(new Event('characteristicvaluechanged'));
   }
  }
  const command=new C(),response=new C(),telemetry=new C();
  window.testBle.emit=frames=>{
    const bytes=Uint8Array.from(frames.flat());telemetry.value=new DataView(bytes.buffer);telemetry.dispatchEvent(new Event('characteristicvaluechanged'));
  };
  const device=new EventTarget();device.name='ESP-EXO';device.id='isolated-diagnostic-test';
  device.gatt={connected:false,async connect(){this.connected=true;return this;},async getPrimaryService(){return {async getCharacteristic(uuid){return uuid.startsWith('f7a10002')?command:uuid.startsWith('f7a10003')?response:telemetry;}};},disconnect(){this.connected=false;device.dispatchEvent(new Event('gattserverdisconnected'));}};
  Object.defineProperty(navigator,'bluetooth',{configurable:true,value:{async requestDevice(){return device;}}});
 },{payloads});
 await page.goto(process.env.EXO_TEST_URL??'http://127.0.0.1:4173/exo');
 await page.getByRole('button',{name:'选择 ESP-EXO',exact:true}).click();
 await page.waitForFunction(()=>!Array.from(document.querySelectorAll('button')).find(b=>b.textContent.trim()==='刷新全部状态')?.disabled,{}, {timeout:20000});

 await page.locator('#exo-nav-live').click();
 await page.waitForFunction(()=>window.testBle.stream);
 await page.getByRole('button',{name:'开始记录',exact:true}).filter({visible:true}).click();
 await page.waitForFunction(()=>document.querySelector('[aria-label="行走数据记录"]')?.textContent.includes('记录中'));
 await page.evaluate(({frames,healthFrames})=>{
  const template=Uint8Array.from(frames.flat()),healthTemplate=Uint8Array.from(healthFrames.flat());
  window.longTest={received:0,checkpoints:[],cloneCount:0,cloneMs:0,maxCloneMs:0};
  const clone=window.structuredClone.bind(window);
  window.structuredClone=(...args)=>{const start=performance.now();const result=clone(...args);const ms=performance.now()-start;window.longTest.cloneCount++;window.longTest.cloneMs+=ms;window.longTest.maxCloneMs=Math.max(window.longTest.maxCloneMs,ms);return result;};
  window.longTest.emitSecond=sec=>{
   for(let j=1;j<=10;j++){
    const seq=sec*10+j,ms=seq*100,buf=new Uint8Array(140),v=new DataView(buf.buffer);
    for(let i=0;i<7;i++){
     const off=i*20;buf.set([1,j===1?5:seq%2===1?3:1,1<<i,3],off);v.setUint16(off+4,1,true);v.setUint32(off+6,seq,true);v.setUint32(off+10,ms,true);
     v.setInt16(off+16,i===0?(seq%300+100):i===3?5000:i===5?2000:200,true);
     v.setInt16(off+18,i===0?-(seq%300+100):i===3?8000:i===5?8000:500,true);v.setUint16(off+14,1,true);
    }
    window.testBle.emit([[...buf]]);
    if(seq%2===1){const d=template.slice(),dv=new DataView(d.buffer);for(let o=0;o<d.length;o+=20)dv.setUint32(o+6,seq,true);for(let o=0;o<d.length;o+=140)window.testBle.emit([[...d.slice(o,o+140)]]);}
    if(j===1){const d=healthTemplate.slice(),dv=new DataView(d.buffer);for(let o=0;o<d.length;o+=20)dv.setUint32(o+6,seq,true);for(let o=0;o<d.length;o+=140)window.testBle.emit([[...d.slice(o,o+140)]]);}
    window.longTest.received++;
   }
  };
 },{frames,healthFrames});
 const checkpoints=[];
 for(let sec=0;sec<seconds;sec++){
  await page.evaluate(sec=>window.longTest.emitSecond(sec),sec);
  await page.clock.fastForward(1000);
  await page.waitForFunction(()=>window.saveStats.count>=window.longTest.received,{}, {polling:20,timeout:20000});
  if((sec+1)%250===0||sec===999||sec===1000||sec===seconds-1){
   const state=await page.evaluate(()=>({received:window.longTest.received,cloneCount:window.longTest.cloneCount,cloneMs:window.longTest.cloneMs,maxCloneMs:window.longTest.maxCloneMs,
    status:document.querySelector('.exo-scope-status')?.textContent,
    latest:document.querySelector('[aria-label="髋角度波形"] .exo-scope-readings')?.textContent,
    record:[...document.querySelectorAll('[aria-label="行走数据记录"] [role="status"]')].map(e=>e.textContent),
    saves:window.saveStats,heap:performance.memory?.usedJSHeapSize}));
   const before=Date.now();
   await page.getByRole('button',{name:'标记：双腿已停住',exact:true}).filter({visible:true}).click({timeout:3000});
   state.buttonLatencyMs=Date.now()-before;
   checkpoints.push(state);console.log(JSON.stringify(state));
   await writeFile(out+'/progress.json',JSON.stringify(checkpoints,null,2));
  }
 }
 await page.getByRole('button',{name:'停止并保存记录',exact:true}).filter({visible:true}).click();
 await page.clock.fastForward(1000);
 const saved=await page.evaluate(()=>new Promise((resolve,reject)=>{
  const r=indexedDB.open('esp-exo-walking-recordings');r.onerror=()=>reject(String(r.error));r.onsuccess=()=>{
   const db=r.result,t=db.transaction(['sessions','samples']);const all=t.objectStore('sessions').getAll();all.onsuccess=()=>{
    const meta=all.result.at(-1),q=t.objectStore('samples').index('session').getAll(meta.id);q.onsuccess=()=>resolve({meta:{count:meta.count,events:meta.events.length,endedAt:meta.endedAt},diagnostics:q.result.filter(r=>r.sample.assistDiagnosticWords).length,health:q.result.filter(r=>r.sample.controlHealthWords).length,rows:q.result.length,last:q.result.reduce((m,r)=>Math.max(m,r.sample.sampleSequence),0),first:q.result.reduce((m,r)=>Math.min(m,r.sample.sampleSequence),Infinity)});
   };
  };
 }));
 assert.equal(saved.rows,seconds*10);assert.equal(saved.meta.count,seconds*10);assert.equal(saved.first,1);assert.equal(saved.last,seconds*10);
 assert.equal(saved.diagnostics,seconds*5);assert.equal(saved.health,seconds);
 assert.ok(checkpoints.at(-1).saves.commits>=seconds);
 assert.ok(checkpoints.at(-1).saves.eventWrites>seconds/4 || saved.meta.events>seconds/4);
 assert.doesNotMatch(await page.locator('body').innerText(),/遥测解析失败/);
 // Reload removes the in-memory recorder: export and playback must hydrate stored events.
 await page.reload();
 await page.locator('#exo-nav-records').click();
 const panel=page.locator('[aria-label="行走数据记录"]').filter({visible:true});
 await panel.locator('summary').click();
 const download=page.waitForEvent('download');
 await panel.getByRole('button',{name:'下载完整 JSONL',exact:true}).click();
 const exported=out+'/reloaded.jsonl';await(await download).saveAs(exported);
 const lines=(await readFile(exported,'utf8')).trim().split('\n').map(JSON.parse);
 assert.equal(lines[0].count,seconds*10);
 assert.ok(lines[0].events.length>seconds/4);
 assert.ok(lines[0].events.some(e=>e.type==='wearer_motion_marker'));
 assert.equal(lines.filter(r=>r.type==='sample').length,seconds*10);
 await panel.getByRole('button',{name:'回放',exact:true}).click();
 await page.waitForFunction(()=>document.querySelector('.exo-playback')?.textContent.includes('人工动作标记'));
 assert.deepEqual(errors,[]);
 await writeFile(out+'/result.json',JSON.stringify({pass:true,simulatedSeconds:seconds,hardware:false,checkpoints,saved},null,2));
 console.log(`PASS ${seconds} simulated seconds, complete IndexedDB record, page responsive`);
}catch(e){await writeFile(out+'/browser-error.txt',await page.locator('body').innerText());throw e;}finally{await browser.close();}
