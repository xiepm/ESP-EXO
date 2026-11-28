import assert from 'node:assert/strict';
import {readFile,writeFile,mkdir} from 'node:fs/promises';
import {chromium} from '/home/xpm/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright/index.mjs';
import {parseResponse} from '../web-bluetooth-console/lib/exo-ble-protocol.ts';
const layer2=true;
const dynamicsTest=true;
const coreTest=dynamicsTest||process.env.EXO_CORE==='1';
const v2=coreTest||process.env.EXO_TRACE_SCHEMA==='2';
const outputDir=process.env.EXO_TEST_OUTPUT??'output/afo-batch2-20261127/browser';
await mkdir(outputDir,{recursive:true});
const phaseFrames=JSON.parse(await readFile('web-bluetooth-console/tests/fixtures/afo-auxiliary-v1.json','utf8'));
const payloads={
 1:[1,1,0,11,42,127,255,20,1,0,0,0],2:[1,0,1,0,0,0,0,0,0,0],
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
    if(payloads[op]){p=[...payloads[op]];if([3,5,9,30,36,39].includes(op))p[0]=r[4];}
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
  const device=new EventTarget();device.name='ESP-EXO';device.id='isolated-chain-test';
  device.gatt={connected:false,async connect(){this.connected=true;return this;},async getPrimaryService(){return {async getCharacteristic(uuid){return uuid.startsWith('f7a10002')?command:uuid.startsWith('f7a10003')?response:telemetry;}};},disconnect(){this.connected=false;device.dispatchEvent(new Event('gattserverdisconnected'));}};
  Object.defineProperty(navigator,'bluetooth',{configurable:true,value:{async requestDevice(){return device;}}});
 },{payloads,phaseFrames,layer2,v2,dynamicsTest});
 await page.goto(process.env.EXO_TEST_URL??'http://127.0.0.1:4173/exo');
 await page.waitForFunction(()=>!Array.from(document.querySelectorAll('button')).find(b=>b.textContent.trim()==='选择 ESP-EXO')?.disabled);
 await page.getByRole('button',{name:'选择 ESP-EXO',exact:true}).click();
 await page.waitForFunction(()=>!Array.from(document.querySelectorAll('button')).find(b=>b.textContent.trim()==='刷新全部状态')?.disabled,{}, {timeout:20000});
 await page.locator('#exo-nav-live').click();

 await page.waitForFunction(()=>window.testBle.writes.some(r=>r[1]===23));
 assert.ok(await page.evaluate(()=>window.testBle.writes.some(r=>r[1]===23&&(r[6]&16)!==0&&r[4]===10)));
 await page.getByRole('button',{name:'开始记录',exact:true}).click();
 await page.getByRole('button',{name:'停止并保存记录',exact:true}).waitFor();
 await page.waitForFunction(()=>!Array.from(document.querySelectorAll('button')).find(b=>b.textContent.trim()==='停止并保存记录')?.disabled);
 await page.evaluate(()=>window.testBle.emit());
 const live=page.locator('[aria-labelledby="exo-nav-live"]');
 assert.equal(await live.getByRole('article',{name:/IMU .*蓝牙波形/}).count(),3);
 assert.equal(await live.getByRole('article',{name:'髋角度同步波形',exact:true}).count(),0);

 assert.ok(await page.evaluate(()=>window.testBle.writes.some(r=>r[1]===23&&(r[6]&8)!==0)));
 const afo=live.getByRole('article',{name:'步态相位 · AFO 参考（辅助）波形',exact:true});
 await afo.getByText('50.00',{exact:true}).waitFor();
 await live.locator('summary:visible').filter({hasText:'逐帧追溯'}).click();
 const details=live.locator('[aria-label="辅助 AFO 逐帧追溯"]:visible');
 await details.getByText(/同侧事件 #9007199254740993/).waitFor();
 assert.ok((await details.innerText()).includes('1299000 / 1299000 / 1300000'));
 assert.ok((await details.innerText()).includes('EMA τ=0.2500'));
 for(const name of ['步态相位 · A 时间法','步态相位 · B 几何法','步态相位 · 内部预测','步态相位 · 最终有效参考'])assert.equal(await live.getByRole('article',{name:name+'波形',exact:true}).count(),1);
 await live.locator('[aria-label=左右髋实时示波器]').screenshot({path:`${outputDir}/waveforms-desktop.png`});
 // Both transports' views share one surface; imported IMU data must not leak into BLE replay.
 const body=live.getByRole('region',{name:'IMU与髋同步波形',exact:true});
 await body.getByLabel('选择 IMU 同步记录文件').setInputFiles('web-bluetooth-console/tests/fixtures/body-wire-v1.txt');
 await body.getByRole('button',{name:'退出同步回放',exact:true}).waitFor();
 assert.equal(await live.getByRole('article').count(),10);
 assert.equal(await live.getByRole('article',{name:'髋角度同步波形',exact:true}).count(),1);
 assert.equal(await live.getByRole('article',{name:'步态相位 · 最终有效参考波形',exact:true}).count(),0);
 await body.getByRole('button',{name:'返回蓝牙实时显示',exact:true}).click();
 await page.getByRole('button',{name:'停止并保存记录',exact:true}).waitFor();
 assert.equal(await body.getByRole('article',{name:'IMU 加速度蓝牙波形'}).locator('path').count(),0);
 assert.equal(await body.getByRole('article',{name:'IMU 加速度蓝牙波形'}).locator('.exo-scope-readings strong').first().innerText(),'—');
 await page.getByRole('button',{name:'停止并保存记录',exact:true}).click();
 await live.getByText(/已保存 4 个蓝牙时刻/).waitFor();
 await page.waitForFunction(async()=>{
  const req=indexedDB.open('esp-exo-walking-recordings',3);const db=await new Promise((r,j)=>{req.onsuccess=()=>r(req.result);req.onerror=j;});
  const q=db.transaction('samples').objectStore('samples').getAll();const rows=await new Promise(r=>q.onsuccess=()=>r(q.result));db.close();
  return rows.length===4&&rows.every(r=>r.sample.afoAuxWords?.every(w=>w?.length===120));
 });
 await page.reload();
 await page.waitForFunction(()=>!Array.from(document.querySelectorAll('button')).find(b=>b.textContent.trim()==='选择 ESP-EXO')?.disabled);
 await page.locator('#exo-nav-live').click();
 await page.locator('#exo-nav-records').click();
 await page.getByRole('button',{name:'查看记录',exact:true}).first().click();
 await page.locator('.exo-playback-filename').filter({hasText:'本地记录'}).waitFor();
 assert.equal(await page.getByRole('radio',{name:/蓝牙髋部/}).count(),0);
 assert.equal(await live.getByRole('article',{name:'IMU 加速度蓝牙波形'}).locator('path').count(),0);
 assert.equal(await live.getByRole('article',{name:'髋角度同步波形',exact:true}).count(),0);
 await live.locator('summary:visible').filter({hasText:'逐帧追溯'}).click();
 await details.getByText(/同侧事件 #9007199254740993/).waitFor();
 await page.getByRole('button',{name:'下一帧',exact:true}).click();
 assert.ok((await details.innerText()).includes('1 无效'));
 await page.getByRole('button',{name:'下一帧',exact:true}).click();
 assert.ok((await details.innerText()).includes('失效'));
 assert.ok((await afo.innerText()).includes('AFO 状态无效或参考尚未映射'));
 assert.ok((await live.getByRole('article',{name:'步态相位 · 最终有效参考波形',exact:true}).innerText()).includes('25.00'));
 await details.screenshot({path:`${outputDir}/replay-desktop.png`});
 await page.setViewportSize({width:390,height:844});
 assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1));
 await details.screenshot({path:`${outputDir}/replay-mobile.png`});
 assert.deepEqual(errors,[]);
 await writeFile(`${outputDir}/browser.json`,JSON.stringify({pass:true,hardware:false,checks:['capability bit64 and request bit11','five independent phase waveforms','source/observation/output timestamps','64-bit event identity','IndexedDB save/reload','frame stepping to auxiliary invalid state leaves main reference intact','desktop and mobile','no JS errors']},null,2));
 console.log('PASS auxiliary browser live, persistence, replay and mobile');
}catch(e){await writeFile(`${outputDir}/browser-error.txt`,await page.locator('body').innerText());throw e;}finally{await browser.close();}
