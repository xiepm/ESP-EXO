import assert from 'node:assert/strict';
import {mkdir,writeFile} from 'node:fs/promises';
import {chromium} from '/home/xpm/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright/index.mjs';
const dir=process.env.EXO_TEST_OUTPUT??'output/afo-live-recovery-20261130';
await mkdir(dir,{recursive:true});
const payloads={
 1:[1,1,0,11,48,127,255,20,1,0,0,0],2:[1,0,1,0,0,0,0,0,0,0],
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

payloads[2][0]=3; // Already RUNNING; telemetry must never issue a motor command.
const browser=await chromium.launch({executablePath:'/usr/bin/google-chrome',headless:true,args:['--no-sandbox']});
const checks=[];
try {
 for(const scenario of ['normal','reject-expanded','lost-subscription','detail-starvation']) {
  const page=await browser.newPage({viewport:{width:1440,height:1000}}),errors=[];
  page.on('pageerror',e=>errors.push(e.message));
  await page.addInitScript(({payloads,scenario})=>{
   const t=window.testBle={writes:[],stream:false,starts:0,stops:0,seq:0,mask:127,rate:10,full:false,recovered:false,healthy:false};
   class C extends EventTarget {
    async startNotifications(){if(this===telemetry&&t.stops)t.recovered=true;return this;}
    async stopNotifications(){if(this===telemetry){t.stops++;t.stream=false;}return this;}
    async writeValueWithResponse(buffer){
     const r=[...new Uint8Array(buffer)],op=r[1],id=r[2];t.writes.push(r);let p;
     await new Promise(resolve=>setTimeout(resolve,20));
     if(op===39){const b=new Uint8Array(16),v=new DataView(b.buffer);b.set([r[4],15,5,0]);[t.seq/10,-20,60].forEach((x,i)=>v.setFloat32(4+i*4,x,true));p=[...b];}
     else if(payloads[op]){p=[...payloads[op]];if([3,5,9,30,36].includes(op))p[0]=r[4];}
     else if(op===23){
      t.starts++;t.mask=r[5]+256*r[6];t.rate=r[4];t.full=!!(t.mask&0xf800);
      const reject=scenario==='reject-expanded'&&t.full&&!t.healthy;
      t.stream=!reject;t.seq=0;p=[reject?0x24:0,3,0,0];
     }else if(op===24){t.stream=false;p=[0,3,0,0];}
     else if(op===8)p=[t.stream?1:0,t.rate,t.mask&127,0,t.starts,0,0,0,0,0,0,0,0,0,0,32];
     else if(op===44)p=[0,3,0,127];
     else throw Error('Unexpected actuator/config command '+op);
     const reply=Uint8Array.of(1,op|128,id,p.length,...p);response.value=new DataView(reply.buffer);response.dispatchEvent(new Event('characteristicvaluechanged'));
    }
   }
   const command=new C(),response=new C(),telemetry=new C();
   setInterval(()=>{
    if(!t.stream)return;
    if(!t.healthy&&(scenario==='lost-subscription'&&!t.recovered||scenario==='detail-starvation'&&t.full))return;
    t.seq++;
    for(const channel of [1,2,4,8,16,32,64]){
     const b=new Uint8Array(20),v=new DataView(b.buffer);b.set([1,(t.mask&0x1000)?((t.mask&0x0800)?13:9):1,channel,63]);
     v.setUint16(4,t.starts,true);v.setUint32(6,t.seq,true);v.setUint32(10,t.seq*(1000/t.rate),true);
     v.setInt16(16,channel===8||channel===32?(t.seq*100)%10000:Math.round(1000*Math.sin(t.seq/10)),true);
     v.setInt16(18,channel===8||channel===32?(t.seq*100+5000)%10000:Math.round(1000*Math.cos(t.seq/10)),true);
     telemetry.value=new DataView(b.buffer);telemetry.dispatchEvent(new Event('characteristicvaluechanged'));
    }
   },200);
   const device=new EventTarget();device.name='ESP-EXO';device.id='isolated-afo-'+scenario;
   device.gatt={connected:false,async connect(){this.connected=true;return this;},async getPrimaryService(){return {async getCharacteristic(uuid){return uuid.startsWith('f7a10002')?command:uuid.startsWith('f7a10003')?response:telemetry;}};},disconnect(){this.connected=false;device.dispatchEvent(new Event('gattserverdisconnected'));}};
   Object.defineProperty(navigator,'bluetooth',{configurable:true,value:{async requestDevice(){return device;}}});
  },{payloads,scenario});
  try {
   await page.goto(process.env.EXO_TEST_URL??'http://127.0.0.1:4175/exo');
   await page.getByRole('button',{name:'选择 ESP-EXO',exact:true}).click();
   await page.waitForFunction(()=>!Array.from(document.querySelectorAll('button')).find(b=>b.textContent.trim()==='刷新全部状态')?.disabled);
   await page.locator('#exo-nav-motion').click();
   await page.getByRole('region',{name:'双高斯联动调参'}).waitFor();
   await page.locator('#exo-nav-live').click();
   const live=page.locator('[aria-labelledby="exo-nav-live"]');
   await live.getByText('LIVE · 数据更新中',{exact:true}).waitFor({timeout:12000});
   await page.waitForTimeout(600);
   for(const name of ['髋角度','髋角速度','步态相位 · 最终有效参考','建议助力','实际加入命令的助力增量','电机反馈力矩']){
    const chart=live.getByRole('article',{name:name+'波形',exact:true});
    assert.notEqual(await chart.locator('.exo-scope-readings strong').first().innerText(),'—',name);
    assert.ok((await chart.locator('path.left').evaluateAll(paths=>paths.map(p=>p.getAttribute('d')))).some(d=>d.includes(' L')),name+' continuous waveform');
   }
   const starts=await page.evaluate(()=>window.testBle.writes.filter(r=>r[1]===23));
   assert.equal(starts.length,scenario==='normal'?1:scenario==='detail-starvation'?3:2);
   const mask=starts.at(-1)[5]+256*starts.at(-1)[6];
   assert.equal(mask,scenario==='normal'?0xb87f:scenario==='lost-subscription'?0xb07f:127);
   if(scenario==='lost-subscription'||scenario==='detail-starvation')assert.ok(await page.evaluate(()=>window.testBle.stops>0));
   if(scenario!=='normal') {
   // Explicitly retry the complete stream after the link has recovered.
   await page.evaluate(()=>{window.testBle.healthy=true;});
   await page.getByRole('button',{name:'重试完整遥测',exact:true}).click();
   await page.waitForFunction(()=>window.testBle.mask===0xb87f&&window.testBle.seq>2);
   await live.getByText('LIVE · 数据更新中',{exact:true}).waitFor();
   assert.equal(await page.getByRole('button',{name:'重试完整遥测',exact:true}).count(),0);
   }
   assert.ok(!(await page.evaluate(()=>window.testBle.writes)).some(r=>[16,17,20,21,22,25,46,47].includes(r[1])));
   assert.deepEqual(errors,[]);
   await live.screenshot({path:`${dir}/${scenario}.png`});
   checks.push({scenario,pass:true,starts:starts.length});
   console.log('PASS '+scenario);
  }catch(e){await writeFile(`${dir}/${scenario}-failure.txt`,String(e)+'\n'+await page.locator('body').innerText());throw e;}
  finally{await page.close();}
 }
 await writeFile(`${dir}/result.json`,JSON.stringify({hardware:false,checks},null,2));
}finally{await browser.close();}
