import assert from 'node:assert/strict';
import {readFile,writeFile,mkdir} from 'node:fs/promises';
import {chromium} from '/home/xpm/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright/index.mjs';
import {parseResponse} from '../web-bluetooth-console/lib/exo-ble-protocol.ts';
const layer2=true;
const dynamicsTest=process.env.EXO_DYNAMICS==='1';
const coreTest=dynamicsTest||process.env.EXO_CORE==='1';
const v2=coreTest||process.env.EXO_TRACE_SCHEMA==='2';
const outputDir=process.env.EXO_TEST_OUTPUT??'output/phase-trace-20261126';
await mkdir(outputDir,{recursive:true});
const phaseFrames=JSON.parse(await readFile(dynamicsTest?'web-bluetooth-console/tests/fixtures/phase-dynamics-v1.json':coreTest?'web-bluetooth-console/tests/fixtures/phase-core-v1.json':`web-bluetooth-console/tests/fixtures/phase-trace-v${v2?2:1}.json`,'utf8'));
if(coreTest)for(let i=phaseFrames.length-1;i>=0;i--)if(phaseFrames[i][1]===8&&phaseFrames[i][2]===1&&new DataView(Uint8Array.from(phaseFrames[i]).buffer).getUint32(6,true)===3)phaseFrames.splice(i,1);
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
    else if(op===44){p=window.testBle.unsupported?[0x22,1,0,0]:[0,1,0,window.testBle.disabled?0:layer2?(dynamicsTest?63:v2?31:15):3];}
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
 await live.getByRole('article',{name:'步态相位 · A 时间法波形',exact:true}).getByText('30.00',{exact:true}).waitFor();
 await live.locator('summary:visible').filter({hasText:'逐帧追溯'}).click();
 const details=live.locator('[aria-label="相位与力矩逐帧追溯"]:visible');
 await details.getByText('本窗口无新事件。',{exact:true}).first().waitFor();
 assert.ok((await details.innerText()).includes('控制帧 21'));
 if(v2) {
  const prediction=live.getByRole('article',{name:'步态相位 · 内部预测波形',exact:true});
  const reference=live.getByRole('article',{name:'步态相位 · 最终有效参考波形',exact:true});
  const permission=live.getByRole('article',{name:'相位层助力许可波形',exact:true});
  assert.ok((await prediction.innerText()).includes('33.00'));
  assert.ok(!(await reference.innerText()).includes('33.00'));
  assert.ok((await reference.innerText()).includes('53.00'));
  assert.ok((await permission.innerText()).includes('0.00'));
  assert.ok((await permission.innerText()).includes('1.00'));
  assert.ok((await details.innerText()).includes('相图'));
 }

 if(dynamicsTest) {
  assert.ok((await live.getByRole('article',{name:'第二层 · 周期频率波形',exact:true}).innerText()).includes('1.00'));
  assert.ok((await live.getByRole('article',{name:'第二层 · 频率变化率波形',exact:true}).innerText()).includes('-0.13'));
  assert.ok((await live.getByRole('article',{name:'第二层 · 相位不确定性指标波形',exact:true}).innerText()).includes('12.00'));
 }
 await live.locator('.exo-scope-grid').screenshot({path:`${outputDir}/waveforms-desktop.png`});
 await page.getByRole('button',{name:'停止并保存记录',exact:true}).click();
 await live.getByText(/已保存 3 个蓝牙时刻/).waitFor();
 await page.waitForFunction(async()=>{
  const req=indexedDB.open('esp-exo-walking-recordings',3);const db=await new Promise((r,j)=>{req.onsuccess=()=>r(req.result);req.onerror=j;});
  const q=db.transaction('samples').objectStore('samples').getAll();const rows=await new Promise(r=>q.onsuccess=()=>r(q.result));db.close();
  return rows.length===3&&rows.every(r=>r.sample.phaseTraceWords?.[0])&&
    rows.filter(r=>r.sample.phaseTraceWords?.[1]).length>=2;
 });
 // Reload verifies persisted IndexedDB data instead of component-memory state.
 await page.reload();
 await page.waitForFunction(()=>!Array.from(document.querySelectorAll('button')).find(b=>b.textContent.trim()==='选择 ESP-EXO')?.disabled);
 await page.locator('#exo-nav-records').click();
 await page.waitForFunction(()=>document.querySelector('#exo-nav-records')?.getAttribute('aria-current')==='page');
 await page.getByRole('button',{name:'查看记录',exact:true}).first().click();
 await page.locator('.exo-playback-filename').filter({hasText:'本地记录'}).waitFor();
 await page.getByRole('button',{name:'下一帧',exact:true}).click();
 await live.locator('summary:visible').filter({hasText:'逐帧追溯'}).click();
 await details.getByText(/屈髋峰 #9007199254740993/).first().waitFor();
 const t=await details.innerText();assert.ok(t.includes('局部反弹'));assert.ok(t.includes('LOCKED'));assert.ok(t.includes('配置曲线'));assert.ok(t.includes('1065000'));
 assert.equal(await live.locator('svg title').filter({hasText:'#9007199254740993'}).count(),2);
 await details.screenshot({path:`${outputDir}/replay-desktop.png`});
 await page.setViewportSize({width:390,height:844});
 assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1));
 await details.screenshot({path:`${outputDir}/replay-mobile.png`});
 await page.getByRole('button',{name:'下一帧',exact:true}).click();
 await details.getByText('本窗口无新事件。',{exact:true}).first().waitFor();
 assert.ok((await details.innerText()).includes('控制帧 21'));
 if(v2) {
  const prediction=live.getByRole('article',{name:'步态相位 · 内部预测波形',exact:true});
  const reference=live.getByRole('article',{name:'步态相位 · 最终有效参考波形',exact:true});
  const permission=live.getByRole('article',{name:'相位层助力许可波形',exact:true});
  assert.ok((await prediction.innerText()).includes('33.00'));
  assert.ok(!(await reference.innerText()).includes('33.00'));
  assert.ok((await reference.innerText()).includes('53.00'));
  assert.ok((await permission.innerText()).includes('0.00'));
  assert.ok((await permission.innerText()).includes('1.00'));
  assert.ok((await details.innerText()).includes('相图'));
 }

 assert.deepEqual(errors,[]);
 await writeFile(`${outputDir}/browser.json`,JSON.stringify({pass:true,hardware:false,
 schema:dynamicsTest?3:v2?2:1,dynamicsTest,priorityCoreWithMissingRightTrace:coreTest,checks:['separate prediction / valid reference / permission','trace capability + 10Hz opt-in','live A/B/reference','three sample rows with explicit trace completeness saved to IndexedDB','reload and saved replay','frame stepping updates event/status/torque','event markers at te','64-bit IDs preserved','desktop/mobile','no JS errors']},null,2));
 console.log('PASS browser trace, persistence, frame stepping, event timing, desktop/mobile');
}catch(e){await writeFile(`${outputDir}/browser-error.txt`,await page.locator('body').innerText());throw e;}finally{await browser.close();}
