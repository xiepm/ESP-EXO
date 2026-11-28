/** Isolated simulated BLE browser test. Never uses real hardware. */
import assert from 'node:assert/strict';
import {readFile,writeFile} from 'node:fs/promises';
import {chromium} from '/home/xpm/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright/index.mjs';
import {parseRecordingPlayback} from '../web-bluetooth-console/lib/exo-recording-playback.ts';
const out=process.env.EXO_TEST_OUTPUT??'output/assist-noise-0.11.38/browser';
const frames=JSON.parse(await readFile('web-bluetooth-console/tests/fixtures/assist-diagnostic-0.11.31.json','utf8'));
const healthFrames=JSON.parse(await readFile('web-bluetooth-console/tests/fixtures/control-health-0.11.33.json','utf8'));
const payloads={
 1:[1,1,0,11,38,127,255,20,1,0,0,0],2:[1,0,1,0,0,0,0,0,0,0],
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
 await page.addInitScript(({payloads})=>{
  window.testBle={writes:[],stream:false,mask:123,rate:10};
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
 await page.locator('#exo-nav-motion').click();
 const strategy=page.getByRole('combobox',{name:'助力策略',exact:true});
 assert.equal(await strategy.isEnabled(),true,'strategy dropdown is enabled');
 assert.equal(await strategy.locator('option[value="5"]').isEnabled(),true,'0.11.38 AFO option is enabled');
 await strategy.selectOption('5');assert.equal(await strategy.inputValue(),'5');
 assert.equal(await page.getByLabel('最大附加助力力矩（N·m）',{exact:true}).isEnabled(),true);
 assert.equal(await page.getByLabel('左髋助力等级',{exact:true}).isEnabled(),true);
 assert.equal(await page.getByLabel('右髋助力等级',{exact:true}).isEnabled(),true);
 assert.equal(await page.getByRole('button',{name:'保存助力设置并读回',exact:true}).isEnabled(),true);

 await page.locator('.exo-motion-plan').screenshot({path:out+'/afo-selection.png'});
 await page.locator('#exo-nav-live').click();
 assert.equal(await page.getByText('自 0.11.35 起，相位置信度仅供观察，不参与助力大小或开关；计算时相位增益为 100%。实际相位失效仍暂停助力。',{exact:true}).count(),1);
 await page.waitForFunction(()=>window.testBle.stream,{}, {timeout:20000});
 const panel=page.getByRole('article',{name:'助力成因分析',exact:true}).first();
 const wave=(n)=>{const f=new Uint8Array(20),v=new DataView(f.buffer);f.set([1,5,1,3]);v.setUint16(4,1,true);v.setUint32(6,n,true);v.setUint32(10,1000+n*100,true);v.setInt16(14,1050,true);v.setInt16(16,2000,true);return [...f];};
 await page.evaluate(frames=>window.testBle.emit(frames),[wave(1)]);
 for(let i=0;i<15;i+=7)await page.evaluate(frames=>window.testBle.emit(frames),frames.slice(i,Math.min(15,i+7)));
 await page.waitForFunction(()=>document.querySelector('[aria-label="助力成因分析"]')?.textContent.includes('待齐或缺失 1 组'));
 assert.equal(await panel.getByText('0.045 N·m',{exact:true}).count(),0,'partial pages must not be shown as a valid snapshot');
 await page.evaluate(frames=>window.testBle.emit(frames),frames.slice(15));
 await page.waitForFunction(()=>document.querySelector('[aria-label="助力成因分析"]')?.textContent.includes('完整诊断 1 / 应有 1'));
 assert.match(await panel.innerText(),/右腿 · 速度增益为零/);
 assert.match(await panel.innerText(),/控制周期/);
 assert.equal(await panel.getByText('0.045 N·m',{exact:true}).count(),2);
 const health=page.getByRole('region',{name:'控制周期与首次锁存证据'}).first();
 for(let i=0;i<22;i+=7)await page.evaluate(frames=>window.testBle.emit(frames),healthFrames.slice(i,Math.min(22,i+7)));
 await page.waitForFunction(()=>document.querySelector('[aria-label="控制周期与首次锁存证据"]')?.textContent.includes('完整 0 / 已标记 1'));
 assert.equal(await page.getByText('左腿首次锁存',{exact:true}).count(),0);
 await page.evaluate(frames=>window.testBle.emit(frames),healthFrames.slice(22));
 await page.waitForFunction(()=>document.querySelector('[aria-label="控制周期与首次锁存证据"]')?.textContent.includes('实际频率 100.0 Hz'));
 assert.match(await health.innerText(),/绝对角度\/速度异常/);
 assert.match(await health.innerText(),/反馈间隔 10000 μs/);
 await page.evaluate(frames=>window.testBle.emit(frames),[wave(3)]);
 await page.waitForFunction(()=>document.querySelector('[aria-label="助力成因分析"]')?.textContent.includes('完整诊断 1 / 应有 2'));
 const velocity=wave(3);velocity[2]=2;velocity.fill(0,16,20);
 await page.evaluate(frames=>window.testBle.emit(frames),[velocity]);
 await page.waitForFunction(()=>[...document.querySelectorAll('[aria-label="髋角速度波形"] strong')].slice(0,2).every(e=>e.textContent==='0.00'));
 const speedChart=page.getByRole('article',{name:'髋角速度波形',exact:true}).first();
 assert.deepEqual(await speedChart.locator('strong').allTextContents(),['0.00','0.00']);
 assert.match(await page.locator('.exo-gait-reference').first().innerText(),/0.11.38 的髋角速度由位置抗噪估计/);
 await speedChart.screenshot({path:out+'/velocity-zero.png'});
 await panel.screenshot({path:out+'/browser-diagnostic-desktop.png'});
 const download=page.waitForEvent('download');await page.getByRole('button',{name:'导出遥测 CSV',exact:true}).click();
 const csvFile=out+'/browser-diagnostic.csv';await(await download).saveAs(csvFile);
 const parsed=parseRecordingPlayback(await readFile(csvFile,'utf8'),'browser-diagnostic.csv');
 assert.equal(parsed.segments[0].samples.length,2);assert.ok(parsed.segments[0].samples[0].assistDiagnosticWords);assert.ok(parsed.segments[0].samples[0].controlHealthWords);assert.equal(parsed.segments[0].samples[1].controlHealthWords,undefined);
 assert.equal(parsed.segments[0].samples[1].assistDiagnosticWords,undefined);
 assert.equal(parsed.segments[0].samples[1].leftVelocityDegS,0);assert.equal(parsed.segments[0].samples[1].rightVelocityDegS,0);
 await page.getByLabel('选择回放记录文件',{exact:true}).setInputFiles(csvFile);
 await page.waitForFunction(()=>document.querySelector('.exo-playback [aria-label="助力成因分析"]')?.textContent.includes('完整诊断 1 / 应有 1'));
 const replay=page.locator('.exo-playback [aria-label="助力成因分析"]');
 assert.match(await replay.innerText(),/右腿 · 速度增益为零/);assert.match(await replay.innerText(),/绝对角度\/速度异常/);
 await page.setViewportSize({width:390,height:844});
 assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1),'mobile horizontal overflow');
 await panel.screenshot({path:out+'/browser-diagnostic-mobile.png'});
 assert.deepEqual(errors,[]);
 const writes=await page.evaluate(()=>window.testBle.writes);
 assert.ok(writes.some(r=>r[1]===23&&(r[6]&192)===192),'diagnostics and batches must be explicitly requested');
 assert.ok(writes.every(r=>[1,2,3,4,5,6,7,8,9,10,11,23,24,27,30,32,34,36,39].includes(r[1])),'no motion commands');
 await writeFile(out+'/browser-result.json',JSON.stringify({pass:true,hardware:false,checks:['0.11.38 handshake','zero velocity BLE/curve/CSV and source description','AFO option, levels, maximum and save enabled with valid base; no motion commands','health page loss and assembly','first-fault predicate and before/after inputs','diagnostic opt-in','C encoder fixture','incomplete pages','same-sample update','zero reason','CSV export and replay','desktop/mobile','no motion commands'],requests:writes.length},null,2));
 console.log('PASS isolated browser synchronized diagnostics, missing pages, CSV replay, desktop/mobile; no hardware');
}catch(e){await writeFile(out+'/browser-error.txt',await page.locator('body').innerText());throw e;}finally{await browser.close();}
