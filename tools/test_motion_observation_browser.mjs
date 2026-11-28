import assert from 'node:assert/strict';
import {readFile,writeFile} from 'node:fs/promises';
import {chromium} from '/home/xpm/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright/index.mjs';
import {parseResponse} from '../web-bluetooth-console/lib/exo-ble-protocol.ts';
const observationFrames=JSON.parse(await readFile('web-bluetooth-console/tests/fixtures/motion-observation-v1.json','utf8'));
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
 await page.addInitScript(({payloads,observationFrames})=>{
  window.testBle={writes:[],stream:false,badToken:false,observationState:2,unsupported:false};
  class C extends EventTarget {
   async startNotifications(){return this;}async stopNotifications(){return this;}
   async writeValueWithResponse(buffer){
    const r=[...new Uint8Array(buffer)];window.testBle.writes.push(r);const op=r[1],id=r[2];let p;
    if(payloads[op]){p=[...payloads[op]];if([3,5,9,30,36,39].includes(op))p[0]=r[4];}
    else if(op===23){window.testBle.stream=true;p=[0,1,0,0];}
    else if(op===8){p=[window.testBle.stream?1:0,10,127,0,1,0,0,0,0,0,0,0,0,0,0,32];}
    else if(op===43){
      if(window.testBle.unsupported)p=[0x22,0,1,0];
      else {p=observationFrames[r[5]].slice(4);if(r[5]===0)p[6]=window.testBle.observationState;
        if(window.testBle.badToken&&r[5]===8)p[2]=18;}
    }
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
  const device=new EventTarget();device.name='ESP-EXO';device.id='isolated-chain-test';
  device.gatt={connected:false,async connect(){this.connected=true;return this;},async getPrimaryService(){return {async getCharacteristic(uuid){return uuid.startsWith('f7a10002')?command:uuid.startsWith('f7a10003')?response:telemetry;}};},disconnect(){this.connected=false;device.dispatchEvent(new Event('gattserverdisconnected'));}};
  Object.defineProperty(navigator,'bluetooth',{configurable:true,value:{async requestDevice(){return device;}}});
 },{payloads,observationFrames});
 await page.goto(process.env.EXO_TEST_URL??'http://127.0.0.1:4173/exo');
 await page.getByRole('button',{name:'选择 ESP-EXO',exact:true}).click();
 await page.waitForFunction(()=>!Array.from(document.querySelectorAll('button')).find(b=>b.textContent.trim()==='刷新全部状态')?.disabled,{}, {timeout:20000});
 await page.locator('#exo-nav-live').click();
 const chart=page.getByRole('article',{name:'步态相位（估计）波形',exact:true});
 const estimates=chart.getByLabel('A/B相位估计',{exact:true});
 await estimates.getByText('L 25.00%',{exact:true}).first().waitFor();
 assert.equal(await estimates.getByText('L 25.00%',{exact:true}).count(),1);
 assert.equal(await estimates.getByText('R 25.00%',{exact:true}).count(),1);
 assert.equal(await estimates.getByText('L 75.00%',{exact:true}).count(),1);
 assert.equal(await estimates.getByText('R —',{exact:true}).count(),1);
 assert.equal(await page.getByRole('article',{name:'第一层运动观测',exact:true}).count(),0);
 assert.equal(await page.getByRole('button',{name:'读取第一层快照',exact:true}).count(),0);
 assert.doesNotMatch(await estimates.innerText(),/质量|事件|周期|代次|快照序号/);
 await chart.screenshot({path:'output/layer1-web-20261125/browser-desktop.png'});
 await page.evaluate(()=>window.testBle.badToken=true);
 await estimates.getByText('L —',{exact:true}).first().waitFor();
 assert.equal(await estimates.getByText('L 25.00%',{exact:true}).count(),0,'failed reads clear stale values');
 await page.evaluate(()=>window.testBle.badToken=false);
 await estimates.getByText('L 25.00%',{exact:true}).first().waitFor();
 await page.setViewportSize({width:390,height:844});
 assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1));
 await chart.screenshot({path:'output/layer1-web-20261125/browser-mobile.png'});
 await page.evaluate(()=>window.testBle.observationState=1);
 await estimates.getByText('L —',{exact:true}).first().waitFor();
 await page.evaluate(()=>window.testBle.observationState=0);
 await estimates.getByText('A/B 估计未启用',{exact:false}).waitFor();
 const before=await page.evaluate(()=>window.testBle.writes.filter(r=>r[1]===43).length);
 await page.waitForTimeout(1300);
 assert.equal(await page.evaluate(()=>window.testBle.writes.filter(r=>r[1]===43).length),before);
 // A new connection probes capability again; old firmware receives just page 0.
 await page.evaluate(()=>navigator.bluetooth.requestDevice().then(d=>d.gatt.disconnect()));
 await page.evaluate(()=>window.testBle.unsupported=true);
 await page.locator('#exo-nav-connection').click();
 await page.getByRole('button',{name:'选择 ESP-EXO',exact:true}).click();
 await page.locator('#exo-nav-live').click();
 await estimates.getByText('设备暂不支持 A/B 估计',{exact:false}).waitFor();
 assert.deepEqual(errors,[]);
 const writes=await page.evaluate(()=>window.testBle.writes);
 assert.ok(writes.every(r=>[1,2,3,4,5,6,7,8,9,10,11,23,27,30,32,34,36,39,43].includes(r[1])));
 assert.ok(writes.filter(r=>r[1]===43).every(r=>[0,1,2,8,9].includes(r[5])),'only phase pages are read');
 await writeFile('output/layer1-web-20261125/browser-result.json',JSON.stringify({pass:true,hardware:false,
   checks:['A/B estimates inside existing gait chart','no diagnostic panel/buttons',
    'only 5 phase pages','invalid geometry remains absent','mixed token clears stale estimates',
    'disabled/waiting/old firmware','desktop/mobile','read only'],requests:writes.length},null,2));
 console.log('PASS A/B phase estimates in existing gait chart, automatic phase-only reads, desktop/mobile');
}catch(e){await writeFile('output/layer1-web-20261125/browser-error.txt',await page.locator('body').innerText());throw e;}finally{await browser.close();}
