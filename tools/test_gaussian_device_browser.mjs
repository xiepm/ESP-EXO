import assert from 'node:assert/strict';
import {readFile,writeFile,mkdir} from 'node:fs/promises';
import {chromium} from '/home/xpm/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright/index.mjs';
import {parseResponse} from '../web-bluetooth-console/lib/exo-ble-protocol.ts';
const layer2=true;
const dynamicsTest=true;
const coreTest=dynamicsTest||process.env.EXO_CORE==='1';
const v2=coreTest||process.env.EXO_TRACE_SCHEMA==='2';
const outputDir=process.env.EXO_TEST_OUTPUT??'output/gaussian-device-20261128/browser';
await mkdir(outputDir,{recursive:true});
const phaseFrames=JSON.parse(await readFile('web-bluetooth-console/tests/fixtures/priority-summary-v1.json','utf8'));
const payloads={
 1:[1,1,0,11,45,127,255,20,1,0,0,0],2:[1,0,1,0,0,0,0,0,0,0],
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
    if(op===25){
      payloads[7]=[1,r[5],0,r[6],r[7],16,r[8],r[9],r[10],1,0,7,0,0,0,0];
      payloads[10]=[1,1,r[12],r[13],0,0,152,58];p=[0,1,0,0];
    }else if(op===46){
      window.testBle.staged??=[];window.testBle.staged[r[4]]=r.slice(4);p=[window.testBle.rejectStage?0x24:0,1,0,0];
    }else if(op===47){
      window.testBle.saved=window.testBle.staged.map(a=>{const p=[...a];p[1]|=4;p[14]=1;p[15]=0;return p;});p=[0,1,0,0];
    }else if(op===45){
      p=window.testBle.saved?.[r[4]]??[r[4],0,...Array(14).fill(0)];p=[...p];if(window.testBle.badShape)p[2]++;
    }else if(op===39){window.testBle.readTimes??=[];window.testBle.readTimes.push(performance.now());await new Promise(r=>setTimeout(r,55));const b=new Uint8Array(16),v=new DataView(b.buffer);b[0]=r[4];b[1]=window.testBle.invalidImu?8:r[4]===0?(window.testBle.readTimes.length%2?15:11):9;v.setUint16(2,window.testBle.invalidImu?65535:5,true);(r[4]===0?[30,-20,60]:[1.25,-2.5,3.75].map(x=>x+r[4])).forEach((x,i)=>v.setFloat32(4+i*4,x,true));p=[...b];}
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
 await page.locator('#exo-nav-motion').click();
 const panel=page.getByRole('region',{name:'双高斯联动调参'});await panel.waitFor();
 assert.equal(await page.getByLabel('左髋助力等级',{exact:true}).isVisible(),false);
 assert.ok(await page.getByLabel('高斯最大幅值（N·m）',{exact:true}).isVisible());
 assert.equal(await page.getByRole('tab',{name:'相位与步态',exact:true}).count(),0);
 await page.getByLabel('高斯最大幅值（N·m）').fill('3');
 for(const name of ['参考步态 · 合成分段髋角','参考相位与助力输入相位','参考相位与输入相位的力矩','双高斯模板预览'])assert.ok(await page.getByRole('img',{name,exact:true}).isVisible());
 const total=panel.locator('[data-curve="total"]'),before=await total.getAttribute('d');
 await page.getByLabel('伸髋幅值数值').fill('1.25');assert.notEqual(await total.getAttribute('d'),before);
 await page.getByLabel('伸髋高斯中心滑块').focus();await page.keyboard.press('ArrowRight');assert.equal(await page.getByLabel('伸髋高斯中心数值').inputValue(),'10.1');
 await page.getByRole('button',{name:'复制当前侧到右髋'}).click();
 await page.getByLabel('高斯编辑侧别').selectOption('right');assert.equal(await page.getByLabel('伸髋幅值数值').inputValue(),'1.25');
 // Real pointer checks: full track is reachable and midpoint is not the maximum.
 for(const label of ['伸髋幅值','屈髋幅值','伸髋高斯中心','屈髋高斯中心','伸髋宽度 σ','屈髋宽度 σ']){
  const slider=page.getByLabel(label+'滑块'),value=page.getByLabel(label+'数值');
  await slider.scrollIntoViewIfNeeded();const box=await slider.boundingBox();
  const min=Number(await slider.getAttribute('min')),max=Number(await slider.getAttribute('max'));
  await page.mouse.click(box.x+box.width/2,box.y+box.height/2);
  assert.ok(Math.abs(Number(await value.inputValue())-(min+max)/2)<.15,'midpoint '+label);
  await slider.focus();await page.keyboard.press('End');assert.equal(Number(await value.inputValue()),max);
  await page.keyboard.press('Home');assert.equal(Number(await value.inputValue()),min);
 }
 await page.getByLabel('双侧相同配置').check();
 await page.getByLabel('伸髋幅值数值').fill('1.25');
 await page.getByLabel('屈髋幅值数值').fill('1');
 await page.getByLabel('伸髋宽度 σ数值').fill('8');
 await page.getByLabel('屈髋宽度 σ数值').fill('8');
 await page.getByLabel('高斯编辑侧别').selectOption('left');assert.equal(await page.getByLabel('伸髋幅值数值').inputValue(),'1.25');
 await page.getByLabel('伸髋高斯中心数值').fill('25');
 await page.getByLabel('高斯编辑侧别').selectOption('right');assert.equal(await page.getByLabel('伸髋高斯中心数值').inputValue(),'25');
 // Lowering the maximum constrains both sides, then increasing it preserves actual amplitudes.
 await page.getByLabel('高斯最大幅值（N·m）').fill('.8');
 assert.equal(await page.getByLabel('伸髋幅值数值').inputValue(),'0.8');
 await page.getByLabel('高斯最大幅值（N·m）').fill('3');
 assert.equal(await page.getByLabel('伸髋幅值数值').inputValue(),'0.8');
 await page.getByLabel('高斯观察时刻').fill('40');
 await page.getByLabel('高斯运行方式').selectOption('1');
 await page.getByRole('button',{name:'写入双侧曲线并读回'}).click();
 await page.getByText('双侧曲线及运行设置已写入并读回一致 · RAM 配置，重启需重新写入 · 尚未启动',{exact:true}).waitFor({timeout:20000});
 const writes=await page.evaluate(()=>window.testBle.writes);assert.ok(writes.some(r=>r[1]===47));
 assert.equal(writes.filter(r=>r[1]===46).length,2);
 const config=writes.filter(r=>r[1]===25).at(-1);assert.equal(config[12]+256*config[13],3000,'explicit maximum, not component peak');
 const stages=writes.filter(r=>r[1]===46);assert.deepEqual(stages[0].slice(5),stages[1].slice(5),'linked sides send identical curve values');assert.ok(!writes.some(r=>r[1]===16));
 await page.getByRole('button',{name:'保存曲线到本浏览器'}).click();
 const download=page.waitForEvent('download');await page.getByRole('button',{name:'导出联动数据 CSV'}).click();await(await download).saveAs(outputDir+'/gait.csv');
 await panel.screenshot({path:outputDir+'/desktop.png'});
 await page.getByLabel('高斯最大幅值（N·m）').fill('4');
 await page.getByRole('button',{name:'核对设备曲线'}).click();await page.getByText('设备曲线与当前草稿不同或未配置，请先写入并读回',{exact:true}).waitFor();
 await page.getByLabel('高斯最大幅值（N·m）').fill('3');
 await page.evaluate(()=>window.testBle.badShape=true);
 await page.getByRole('button',{name:'核对设备曲线'}).click();await page.getByText('设备曲线与当前草稿不同或未配置，请先写入并读回',{exact:true}).waitFor();
 await page.evaluate(()=>{window.testBle.rejectStage=true;window.testBle.badShape=false;});
 await page.getByRole('button',{name:'写入双侧曲线并读回'}).click();
 await page.getByText('写入未完成或未核对一致，禁止按新草稿启动',{exact:true}).waitFor();
 assert.equal(await page.evaluate(()=>window.testBle.writes.filter(r=>r[1]===47).length),1,'failed staging must not commit');
 await page.setViewportSize({width:390,height:844});await panel.screenshot({path:outputDir+'/mobile.png'});
 assert.ok(await panel.evaluate(e=>e.scrollWidth<=e.clientWidth+1));assert.deepEqual(errors,[]);
 await writeFile(outputDir+'/result.json',JSON.stringify({pass:true,hardware:false,checks:['four linked plots','old cards hidden','six-field edits and bilateral copy','fixed reference, no gait tab','explicit maximum sent to device','full-range pointer/keyboard sliders','bilateral linked edits','20-byte stage and commit','matching readback','maximum-only mismatch rejected','mismatched readback','rejected stage cannot commit','CSV','mobile','no START'],writes},null,2));
 console.log('PASS Gaussian UI, synthetic reference, mock BLE save/read/rejection, desktop/mobile; no real device');
}catch(e){await writeFile(outputDir+'/failure.txt',String(e)+'\n'+await page.locator('body').innerText());await page.screenshot({path:outputDir+'/failure.png'});throw e;}finally{await browser.close();}
