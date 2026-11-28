import assert from 'node:assert/strict';
import {readFile,writeFile} from 'node:fs/promises';
import {chromium} from '/home/xpm/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright/index.mjs';
import {parseResponse} from '../web-bluetooth-console/lib/exo-ble-protocol.ts';
const layer2=process.env.EXO_TEST_PHASE_CONTROL==='1';
const phaseFrames=JSON.parse(await readFile('web-bluetooth-console/tests/fixtures/phase-stream-v1.json','utf8'));
const payloads={
 1:[1,1,0,11,30,127,255,20,1,0,0,0],2:[1,0,1,0,0,0,0,0,0,0],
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
 await page.addInitScript(({payloads,phaseFrames,layer2})=>{
  window.testBle={writes:[],stream:false,badToken:false};
  class C extends EventTarget {
   async startNotifications(){return this;}async stopNotifications(){return this;}
   async writeValueWithResponse(buffer){
    const r=[...new Uint8Array(buffer)];window.testBle.writes.push(r);const op=r[1],id=r[2];let p;
    if(payloads[op]){p=[...payloads[op]];if([3,5,9,30,36,39].includes(op))p[0]=r[4];}
    else if(op===23){window.testBle.stream=true;p=[0,1,0,0];}
    else if(op===8){p=[window.testBle.stream?1:0,10,127,0,1,0,0,0,0,0,0,0,0,0,0,32];}
    else if(op===44){p=window.testBle.unsupported?[0x22,1,0,0]:[0,1,0,window.testBle.disabled?0:layer2?7:3];}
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
  const device=new EventTarget();device.name='ESP-EXO';device.id='isolated-chain-test';
  device.gatt={connected:false,async connect(){this.connected=true;return this;},async getPrimaryService(){return {async getCharacteristic(uuid){return uuid.startsWith('f7a10002')?command:uuid.startsWith('f7a10003')?response:telemetry;}};},disconnect(){this.connected=false;device.dispatchEvent(new Event('gattserverdisconnected'));}};
  Object.defineProperty(navigator,'bluetooth',{configurable:true,value:{async requestDevice(){return device;}}});
 },{payloads,phaseFrames,layer2});
 await page.goto(process.env.EXO_TEST_URL??'http://127.0.0.1:4173/exo');
 await page.getByRole('button',{name:'选择 ESP-EXO',exact:true}).click();
 await page.waitForFunction(()=>!Array.from(document.querySelectorAll('button')).find(b=>b.textContent.trim()==='刷新全部状态')?.disabled,{}, {timeout:20000});
 await page.locator('#exo-nav-live').click();
 const a=page.getByRole('article',{name:'步态相位 · A 时间法波形',exact:true});
 const b=page.getByRole('article',{name:'步态相位 · B 几何法波形',exact:true});
 const control=page.getByRole('article',{name:'步态相位 · 助力相位参考波形',exact:true});
 await page.waitForFunction(()=>window.testBle.writes.some(r=>r[1]===23));
 await page.waitForFunction(()=>!document.querySelector('#exo-nav-live')?.disabled);
 await page.evaluate(()=>window.testBle.emit());
 await a.getByText('90.00',{exact:true}).waitFor();await b.getByText('98.00',{exact:true}).waitFor();
 const pathsA=await a.locator('path.left').evaluateAll(nodes=>nodes.map(n=>n.getAttribute('d')));
 const pathsB=await b.locator('path.left').evaluateAll(nodes=>nodes.map(n=>n.getAttribute('d')));
 assert.ok(pathsA.some(d=>d.includes(' L')),'A must be a sampled waveform');
 assert.ok(pathsB.some(d=>d.includes(' L')),'B must be a sampled waveform');
 assert.notDeepEqual(pathsA,pathsB);assert.ok(pathsB.length>pathsA.length,'invalid B sample breaks only B');
 await control.getByText('90.00',{exact:true}).waitFor();
 assert.deepEqual(await control.locator('path.left').evaluateAll(nodes=>nodes.map(n=>n.getAttribute('d'))),pathsA,'native fixture control phase uses its own channel');
 assert.ok(await control.evaluate(el=>Boolean(el.compareDocumentPosition(document.querySelector('[aria-label="髋角度波形"]'))&Node.DOCUMENT_POSITION_FOLLOWING)));
 assert.ok(await b.evaluate(el=>Boolean(el.compareDocumentPosition(document.querySelector('[aria-label="步态相位 · 助力相位参考波形"]'))&Node.DOCUMENT_POSITION_FOLLOWING)));
 const live=page.locator('[aria-labelledby="exo-nav-live"]');
 if(layer2)assert.equal(await control.getByText('60% 参考',{exact:true}).count(),0,'hip-peak origin must not show contact-phase reference');
 for(const text of ['连接USB诊断','标记：开始抬腿/行走','读取链路快照','为什么助力变小或变为零','0.11.28 起','A/B 估计快照'])
   assert.equal(await live.getByText(text,{exact:false}).count(),0,text+' removed');
 assert.ok(await a.evaluate(el=>Boolean(el.compareDocumentPosition(document.querySelector('[aria-label="行走数据记录"]'))&Node.DOCUMENT_POSITION_PRECEDING)));
 await page.setViewportSize({width:1440,height:1100});
 await live.screenshot({path:'output/phase-waveforms-20261126/live-desktop.png'});
 await page.setViewportSize({width:390,height:844});
 assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1));
 await live.screenshot({path:'output/phase-waveforms-20261126/live-mobile.png'});
 // Freeze display while subsequent packets continue to arrive.
 await live.locator('summary').getByText('采集设置',{exact:true}).click();
 await page.getByRole('button',{name:'暂停显示（继续采集）',exact:true}).click();
 await page.evaluate(()=>window.testBle.emit(window.testBle.extraFrames));
 await page.waitForTimeout(200);
 assert.deepEqual(await a.locator('path.left').evaluateAll(nodes=>nodes.map(n=>n.getAttribute('d'))),pathsA);
 await page.getByRole('button',{name:'恢复实时显示',exact:true}).click();
 const writes=await page.evaluate(()=>window.testBle.writes);
 assert.ok(writes.some(r=>r[1]===23&&(r[6]&32)!==0),'A/B stream explicitly opted in');
 assert.ok(writes.every(r=>[1,2,3,4,5,6,7,8,9,10,11,23,27,30,32,34,36,39,44].includes(r[1])),'no actuator/control commands');
 assert.equal(writes.filter(r=>r[1]===43).length,0,'no snapshot polling');
 // Legacy and disabled firmware must still stream ordinary channels, without fabricated A/B.
 for(const mode of ['unsupported','disabled']) {
  await page.reload();
  await page.evaluate(mode=>{window.testBle[mode]=true;},mode);
  await page.getByRole('button',{name:'选择 ESP-EXO',exact:true}).click();
  await page.waitForFunction(()=>!Array.from(document.querySelectorAll('button')).find(b=>b.textContent.trim()==='刷新全部状态')?.disabled);
  await page.locator('#exo-nav-live').click();
  await page.waitForFunction(()=>window.testBle.writes.some(r=>r[1]===23));
  await page.evaluate(frames=>window.testBle.emit(frames.filter(f=>f[1]===1)),phaseFrames);
  await page.getByRole('article',{name:'髋角度波形',exact:true}).getByText('16.16',{exact:true}).waitFor();
  await a.getByText('设备尚未启用 A/B 相位遥测',{exact:true}).waitFor();
  assert.equal(await a.locator('path.left').count(),0);
  assert.equal(await b.locator('path.left').count(),0);
  await control.getByText('90.00',{exact:true}).waitFor();
  assert.ok((await control.locator('path.left').count())>0,'legacy control phase remains visible without A/B');
  assert.ok(await page.evaluate(()=>window.testBle.writes.filter(r=>r[1]===23).every(r=>(r[6]&32)===0)));
 }
 assert.deepEqual(errors,[]);
 await writeFile('output/phase-waveforms-20261126/browser-result.json',JSON.stringify({pass:true,hardware:false,
  checks:['C-generated continuous telemetry','distinct A/B waveform paths','existing control reference waveform restored','wraps/gaps/invalid B break paths',
    'recordings/settings before waveforms','removed diagnostics and copy','desktop/mobile','pause','old/disabled firmware preserve ordinary streams','opt-in; no snapshot polling; no control writes'],requests:writes.length},null,2));
 console.log('PASS continuous A/B waveforms with controls first, simplified UI, desktop/mobile, stream opt-in');
}catch(e){await writeFile('output/phase-waveforms-20261126/browser-error.txt',await page.locator('body').innerText());throw e;}finally{await browser.close();}
