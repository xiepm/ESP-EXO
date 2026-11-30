import assert from 'node:assert/strict';
import {mkdir,writeFile} from 'node:fs/promises';
import {chromium} from '/home/xpm/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright/index.mjs';
const dir=process.env.EXO_TEST_OUTPUT??'output/web-live-0_11_48/browser';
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

const browser=await chromium.launch({executablePath:'/usr/bin/google-chrome',headless:true,args:['--no-sandbox']});
const page=await browser.newPage({viewport:{width:1440,height:1100}}),errors=[],checks=[];
page.on('pageerror',e=>errors.push(e.message));
try {
 await page.addInitScript(({payloads})=>{
  const t=window.testBle={writes:[],stream:false,starts:0,subscriptions:0,blocked:true,permanent:false,seq:0,rate:10,mask:127};
  class C extends EventTarget {
   async startNotifications(){if(this===telemetry)t.subscriptions++;return this;}
   async stopNotifications(){return this;}
   async writeValueWithResponse(buffer){
    const r=[...new Uint8Array(buffer)],op=r[1],id=r[2];t.writes.push(r);let p;
    // Simulate real GATT latency and a concurrent attitude poll.
    await new Promise(resolve=>setTimeout(resolve,35));
    if(op===39){const b=new Uint8Array(16),v=new DataView(b.buffer);b.set([r[4],15,5,0]);[t.seq/10,-20,60].forEach((x,i)=>v.setFloat32(4+i*4,x,true));p=[...b];}
    else if(payloads[op]){p=[...payloads[op]];if([3,5,9,30,36].includes(op))p[0]=r[4];}
    else if(op===23){t.starts++;t.stream=true;t.seq=0;t.rate=r[4];t.mask=r[5]+256*r[6];if(t.starts>1&&!t.permanent)t.blocked=false;p=[0,1,0,0];}
    else if(op===24){t.stream=false;p=[0,1,0,0];}
    else if(op===8)p=[t.stream?1:0,t.rate,t.mask&127,0,t.starts,0,0,0,0,0,0,0,0,0,0,32];
    else if(op===44)p=[0,1,0,127];
    else throw new Error('Unexpected command '+op);
    const reply=Uint8Array.of(1,op|128,id,p.length,...p);response.value=new DataView(reply.buffer);response.dispatchEvent(new Event('characteristicvaluechanged'));
   }
  }
  const command=new C(),response=new C(),telemetry=new C();
  t.malformed=()=>{telemetry.value=new DataView(Uint8Array.of(1,1,1).buffer);telemetry.dispatchEvent(new Event('characteristicvaluechanged'));};
  setInterval(()=>{
   if(!device.gatt.connected||!t.stream||t.blocked||t.permanent)return;t.seq++;
   const batch=new Uint8Array(7*20);
   for(let i=0;i<7;i++){const b=batch.subarray(i*20,(i+1)*20),v=new DataView(b.buffer,b.byteOffset,b.byteLength);
    b.set([1,1,1<<i,19]);v.setUint16(4,t.starts,true);v.setUint32(6,t.seq,true);v.setUint32(10,t.seq*(1000/t.rate),true);v.setInt16(16,Math.round(1000*Math.sin(t.seq/10)),true);v.setInt16(18,Math.round(1000*Math.cos(t.seq/10)),true);
   }
   telemetry.value=new DataView(batch.buffer);telemetry.dispatchEvent(new Event('characteristicvaluechanged'));
  },100);
  const device=new EventTarget();device.name='ESP-EXO';device.id='isolated-live-watchdog-test';
  device.gatt={connected:false,async connect(){this.connected=true;return this;},async getPrimaryService(){return {async getCharacteristic(uuid){return uuid.startsWith('f7a10002')?command:uuid.startsWith('f7a10003')?response:telemetry;}};},disconnect(){this.connected=false;device.dispatchEvent(new Event('gattserverdisconnected'));}};
  t.disconnect=()=>device.gatt.disconnect();
  Object.defineProperty(navigator,'bluetooth',{configurable:true,value:{async requestDevice(){return device;}}});
 },{payloads});
 await page.goto(process.env.EXO_TEST_URL??'http://127.0.0.1:4174/exo');
 await page.getByRole('button',{name:'选择 ESP-EXO',exact:true}).click();
 await page.waitForFunction(()=>!Array.from(document.querySelectorAll('button')).find(b=>b.textContent.trim()==='刷新全部状态')?.disabled,{}, {timeout:20000});
 await page.locator('#exo-nav-live').click();
 const live=page.locator('[aria-labelledby="exo-nav-live"]');
 await page.waitForFunction(()=>window.testBle.starts===1);
 await page.waitForFunction(()=>window.testBle.starts===2,{}, {timeout:10000});
 await live.getByText('LIVE · 数据更新中',{exact:true}).waitFor();
 assert.ok(await page.evaluate(()=>window.testBle.subscriptions>=2));
 checks.push('missing first frame: auto resubscribe and real samples received');
 const chart=live.getByRole('article',{name:'髋角度波形',exact:true});
 await page.waitForTimeout(800);
 const first=await chart.locator('.exo-scope-readings strong').first().innerText();
 await page.waitForTimeout(500);
 assert.notEqual(await chart.locator('.exo-scope-readings strong').first().innerText(),first);
 assert.ok(await chart.locator('path').count()>0);checks.push('rendered waveform and values advance');
 await page.getByRole('button',{name:'开始记录',exact:true}).click();
 await page.waitForTimeout(5100); // healthy samples restore the retry budget
 await page.evaluate(()=>{window.testBle.blocked=true;window.testBle.stream=false;});
 await page.waitForFunction(()=>window.testBle.starts===3,{}, {timeout:10000});
 await live.getByText('LIVE · 数据更新中',{exact:true}).waitFor();
 checks.push('device unexpectedly stops stream: automatic recovery despite IMU polling');
 await live.locator('summary').filter({hasText:'采集设置'}).click();
 await page.getByRole('button',{name:'暂停显示（继续采集）',exact:true}).click();
 await live.getByText('显示已暂停 · 采集继续',{exact:true}).waitFor();
 const frozen=await chart.locator('.exo-scope-readings strong').first().innerText();
 await page.waitForTimeout(500);assert.equal(await chart.locator('.exo-scope-readings strong').first().innerText(),frozen);
 await page.getByRole('button',{name:'继续显示最新波形',exact:true}).click();
 await page.waitForTimeout(300);assert.notEqual(await chart.locator('.exo-scope-readings strong').first().innerText(),frozen);
 checks.push('pause visible; resume displays newest data');
 await page.getByRole('button',{name:'停止并保存记录',exact:true}).click();
 await page.waitForFunction(async()=>{
  const req=indexedDB.open('esp-exo-walking-recordings',3),db=await new Promise(r=>req.onsuccess=()=>r(req.result));
  const q=db.transaction('samples').objectStore('samples').getAll(),rows=await new Promise(r=>q.onsuccess=()=>r(q.result));db.close();
  return new Set(rows.map(r=>r.sample.streamSequence)).size>=2;
 });checks.push('recording preserves samples before and after stream recovery');
 await page.getByRole('button',{name:'停止遥测（不停止外骨骼）',exact:true}).click();
 const stopped=await page.evaluate(()=>window.testBle.starts);
 await page.waitForTimeout(3800);assert.equal(await page.evaluate(()=>window.testBle.starts),stopped);
 checks.push('manual stop remains stopped');
 await page.evaluate(()=>{window.testBle.permanent=true;});
 await page.getByRole('button',{name:'重新建立实时采集',exact:true}).click();
 await page.waitForFunction(n=>window.testBle.starts===n+3,stopped,{timeout:12000});
 await page.waitForTimeout(4000);assert.equal(await page.evaluate(()=>window.testBle.starts),stopped+3);
 await live.getByText('自动恢复后仍未收到波形，请重试采集；若仍失败，请重新连接蓝牙。',{exact:true}).waitFor();
 checks.push('permanent missing data: stop after two recovery attempts');
 await page.evaluate(()=>window.testBle.malformed());
 await live.getByText(/收到遥测但解析失败/).waitFor();checks.push('parser failure is visible');
 await page.evaluate(()=>{window.testBle.permanent=false;window.testBle.blocked=true;});
 await page.getByRole('button',{name:'重新建立实时采集',exact:true}).click();
 await live.getByText('LIVE · 数据更新中',{exact:true}).waitFor();
 await page.waitForTimeout(300);assert.equal(await live.getByText(/收到遥测但解析失败/).count(),0);
 await page.evaluate(()=>window.testBle.disconnect());
 await page.locator('#exo-nav-connection').click();
 await page.getByRole('button',{name:'重试已选设备',exact:true}).click();
 await page.waitForFunction(()=>!Array.from(document.querySelectorAll('button')).find(b=>b.textContent.trim()==='刷新全部状态')?.disabled);
 await page.locator('#exo-nav-live').click();
 await live.getByText('LIVE · 数据更新中',{exact:true}).waitFor();
 checks.push('disconnect and reconnect resume live display');
 await page.screenshot({path:`${dir}/recovered.png`,fullPage:true});
 const writes=await page.evaluate(()=>window.testBle.writes);assert.ok(!writes.some(r=>r[1]===16),'no motor START');
 assert.deepEqual(errors,[]);
 await writeFile(`${dir}/result.json`,JSON.stringify({pass:true,hardware:false,checks,starts:await page.evaluate(()=>window.testBle.starts),errors},null,2));
 console.log('PASS '+checks.join('; '));
}catch(e){await writeFile(`${dir}/failure.txt`,String(e)+'\n'+await page.locator('body').innerText());throw e;}finally{await browser.close();}
