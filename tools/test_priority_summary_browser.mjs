import assert from 'node:assert/strict';
import {readFile,writeFile,mkdir} from 'node:fs/promises';
import {chromium} from '/home/xpm/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright/index.mjs';
import {parseResponse} from '../web-bluetooth-console/lib/exo-ble-protocol.ts';
const layer2=true;
const dynamicsTest=true;
const coreTest=dynamicsTest||process.env.EXO_CORE==='1';
const v2=coreTest||process.env.EXO_TRACE_SCHEMA==='2';
const outputDir=process.env.EXO_TEST_OUTPUT??'output/priority-summary-20261128/browser';
await mkdir(outputDir,{recursive:true});
const phaseFrames=JSON.parse(await readFile('web-bluetooth-console/tests/fixtures/priority-summary-v1.json','utf8'));
const payloads={
 1:[1,1,0,11,43,127,255,20,1,0,0,0],2:[1,0,1,0,0,0,0,0,0,0],
 3:[0,63,1,0,0,0,0,0,0,0,0,1,0],4:[6,0,1,0,1],5:Array(15).fill(0),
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
for(const [op,p] of Object.entries(payloads))parseResponse(Uint8Array.of(1,Number(op)|128,1,p.length,...p));
const browser=await chromium.launch({executablePath:'/usr/bin/google-chrome',headless:true,args:['--no-sandbox']});
const page=await browser.newPage({viewport:{width:1440,height:1100}}),errors=[];page.on('pageerror',e=>errors.push(e.message));
try {
 await page.addInitScript(({payloads,phaseFrames,layer2,v2,dynamicsTest})=>{
  window.testBle={writes:[],stream:false,badToken:false};
  class C extends EventTarget {
   async startNotifications(){return this;}async stopNotifications(){return this;}
   async writeValueWithResponse(buffer){
    const r=[...new Uint8Array(buffer)];window.testBle.writes.push(r);const op=r[1],id=r[2];let p;
    if(op===39){window.testBle.readTimes??=[];window.testBle.readTimes.push(performance.now());await new Promise(r=>setTimeout(r,55));const b=new Uint8Array(16),v=new DataView(b.buffer);b[0]=r[4];b[1]=window.testBle.invalidImu?8:r[4]===0?(window.testBle.readTimes.length%2?15:11):9;v.setUint16(2,window.testBle.invalidImu?65535:5,true);(r[4]===0?[30,-20,60]:[1.25,-2.5,3.75].map(x=>x+r[4])).forEach((x,i)=>v.setFloat32(4+i*4,x,true));p=[...b];}
    else if(payloads[op]){p=[...payloads[op]];if([3,5,9,30,36,39].includes(op))p[0]=r[4];}
    else if(op===23){window.testBle.stream=true;p=[0,1,0,0];}
    else if(op===8){p=[window.testBle.stream?1:0,10,127,0,1,0,0,0,0,0,0,0,0,0,0,32];}
    else if(op===44){p=window.testBle.unsupported?[0x22,1,0,0]:[0,1,0,window.testBle.disabled?0:layer2?(dynamicsTest?127:v2?31:15):3];}
    else if(op===42){
      const words=[[1000,1,10,1023,2,0],[9000,8000,8000,1000,1000,1100],
        [5000,8000,2500,1000,1000,500],[400,100,100,90,0,0],[45,45,65506,42,0,1]][r[5]];
      const bytes=new Uint8Array(16),v=new DataView(bytes.buffer);bytes.set([r[4],r[5]]);
      v.setUint16(2,window.testBle.badToken&&r[5]===3?18:17,true);words.forEach((w,i)=>v.setUint16(4+2*i,w,true));p=[...bytes];
    }else throw new Error('Unexpected hardware command '+op);
    const reply=Uint8Array.of(1,op|128,id,p.length,...p);response.value=new DataView(reply.buffer);response.dispatchEvent(new Event('characteristicvaluechanged'));
   }
  }
  const command=new C(),response=new C(),telemetry=new C();
  window.testBle.extraFrames=phaseFrames.slice(-4).map(f=>{const bytes=Uint8Array.from(f),v=new DataView(bytes.buffer);v.setUint32(6,61,true);v.setUint32(10,7000,true);return [...bytes];});
  window.testBle.emit=(frames=phaseFrames)=>{for(const f of frames){const bytes=Uint8Array.from(f);telemetry.value=new DataView(bytes.buffer);telemetry.dispatchEvent(new Event('characteristicvaluechanged'));}};
  let seq=0;
  window.testBle.timer=setInterval(()=>{if(!window.testBle.stream)return;seq++;
   for(const channel of [1,2,8]){const b=new Uint8Array(20),v=new DataView(b.buffer);b.set([1,1,channel,19]);v.setUint16(4,1,true);v.setUint32(6,seq,true);v.setUint32(10,seq*100,true);v.setInt16(16,100,true);v.setInt16(18,200,true);telemetry.value=new DataView(b.buffer);telemetry.dispatchEvent(new Event('characteristicvaluechanged'));}
  },100);
  const device=new EventTarget();device.name='ESP-EXO';device.id='isolated-chain-test';
  device.gatt={connected:false,async connect(){this.connected=true;return this;},async getPrimaryService(){return {async getCharacteristic(uuid){return uuid.startsWith('f7a10002')?command:uuid.startsWith('f7a10003')?response:telemetry;}};},disconnect(){this.connected=false;device.dispatchEvent(new Event('gattserverdisconnected'));}};
  Object.defineProperty(navigator,'bluetooth',{configurable:true,value:{async requestDevice(){return device;}}});
  clearInterval(window.testBle.timer);
 },{payloads,phaseFrames,layer2,v2,dynamicsTest});
 await page.goto(process.env.EXO_TEST_URL??'http://127.0.0.1:4181/exo');
 await page.waitForFunction(()=>!Array.from(document.querySelectorAll('button')).find(b=>b.textContent.trim()==='选择 ESP-EXO')?.disabled);
 await page.getByRole('button',{name:'选择 ESP-EXO',exact:true}).click();
 await page.waitForFunction(()=>!Array.from(document.querySelectorAll('button')).find(b=>b.textContent.trim()==='刷新全部状态')?.disabled,{}, {timeout:20000});
 await page.locator('#exo-nav-live').click();
 await page.waitForFunction(()=>window.testBle.writes.some(r=>r[1]===23));
 await page.getByRole('button',{name:'开始记录',exact:true}).click();
 const live=page.locator('[aria-labelledby="exo-nav-live"]');

 await page.waitForFunction(()=>Array.from(document.querySelectorAll('button')).some(b=>b.textContent.trim()==='停止并保存记录'&&!b.disabled));
 await page.evaluate(()=>window.testBle.emit());
 const chart=live.getByRole('article',{name:'步态相位 · AFO 参考（辅助）波形',exact:true});
 await chart.getByText('50.00',{exact:true}).waitFor();
 await chart.getByText('90.00',{exact:true}).waitFor();
 const paths=await chart.locator('path').evaluateAll(nodes=>nodes.map(n=>n.getAttribute('d')));
 assert.ok(paths.length>=2);assert.ok(paths.every(p=>!p.includes('NaN')));
 await live.getByText('逐帧追溯 · 采样 4',{exact:true}).click();
 const resets=live.getByRole('region',{name:'锁存复位原因'});
 // Section has an accessible name and is visible without full trace pages.
 await resets.getByText(/第 2 次复位段/).waitFor();
 await resets.getByText(/位置跳变/).waitFor();
 await chart.screenshot({path:`${outputDir}/live-afo-summary.png`});
 await resets.screenshot({path:`${outputDir}/reset-reason.png`});
 await page.getByRole('button',{name:'停止并保存记录',exact:true}).click();
 const saved=await page.evaluate(async()=>{
  const req=indexedDB.open('esp-exo-walking-recordings',3);const db=await new Promise((r,j)=>{req.onsuccess=()=>r(req.result);req.onerror=j;});
  const q=db.transaction('samples').objectStore('samples').getAll();const rows=await new Promise(r=>q.onsuccess=()=>r(q.result));db.close();return rows;
 });
 assert.equal(saved.length,4);assert.equal(saved.at(-1).sample.resetSummary[1].count,2);
 assert.equal(saved.at(-1).sample.afoSummary[0].referencePercent,50);
 assert.ok(saved.every(r=>!r.sample.phaseTraceWords&&!r.sample.afoAuxWords));
 await page.locator('#exo-nav-records').click();await page.getByRole('button',{name:'查看记录',exact:true}).first().click();
 const playback=live.getByRole('region',{name:'记录文件回放',exact:true});
 const slider=playback.getByRole('slider');await slider.fill(await slider.getAttribute('max'));
 await playback.getByRole('article',{name:'步态相位 · AFO 参考（辅助）波形',exact:true}).getByText('50.00',{exact:true}).waitFor();
 await page.setViewportSize({width:390,height:844});
 assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1));
 const writes=await page.evaluate(()=>window.testBle.writes);assert.ok(!writes.some(r=>r[1]===16));
 assert.deepEqual(errors,[]);
 await writeFile(`${outputDir}/result.json`,JSON.stringify({passed:true,rows:saved.length,detailedPages:0,resetCount:2,errors},null,2));
 console.log('PASS priority packets: live AFO, reset reason, IndexedDB and replay with zero detail pages, mobile, no START');
}catch(e){await writeFile(`${outputDir}/failure.txt`,String(e)+'\n'+await page.locator('body').innerText());await page.screenshot({path:`${outputDir}/failure.png`});throw e;}finally{await browser.close();}
