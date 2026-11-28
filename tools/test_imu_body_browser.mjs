import assert from 'node:assert/strict';
import {readFile,writeFile,mkdir} from 'node:fs/promises';
import {chromium} from '/home/xpm/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright/index.mjs';
import {bodyCrc} from '../web-bluetooth-console/lib/exo-body-record.ts';
const out=process.env.EXO_TEST_OUTPUT??'output/imu-web-20261128/browser';await mkdir(out,{recursive:true});
const fixture=(await readFile('web-bluetooth-console/tests/fixtures/body-wire-v1.txt','utf8')).trim().split('\n')[1].split(',')[4];
const frames=[];
for(let id=1;id<=150;id++){
 if(id===70)continue;const bytes=Uint8Array.from(fixture.match(/../g),x=>parseInt(x,16)),v=new DataView(bytes.buffer),us=1000000+id*10000;
 const u=(w,x)=>v.setUint32(w*4,x,true),f=(w,x)=>v.setFloat32(w*4,x,true);
 u(2,id);u(3,id);u(5,us);u(7,us-1000);u(9,id>=30&&id<=35?50:255);u(11,us-2000);u(13,us-2500);u(15,id);u(18,us-3000);u(20,us-3500);u(22,id);u(29,us-2000);
 u(25,1);u(26,id);u(28,3);[Math.cos(Math.PI/6),0,0,Math.sin(Math.PI/6)].forEach((x,i)=>f(45+i,x));
 f(36,Math.sin(id/20));f(37,.2*Math.cos(id/20));f(38,1);f(39,20*Math.sin(id/15));f(40,10*Math.cos(id/15));f(41,5);
 for(const b of [96,144]){u(b,us-1000);u(b+2,id);u(b+3,1);u(b+5,11);f(b+6,20*Math.sin(id/20+(b===96?0:Math.PI)));f(b+7,50*Math.cos(id/20));u(b+24,7);u(b+34,id>=100&&id<=110?0:3);u(b+38,us-1000);u(b+44,id);u(b+45,1);u(b+36,1);f(b+46,0);
  for(const k of [18,19,20,21,31])f(b+k,(id%100)/100);}
 frames.push(`BODY,1,1,${id},${Buffer.from(bytes).toString('hex')},${bodyCrc(bytes).toString(16).padStart(8,'0')}`);
}
const browser=await chromium.launch({executablePath:'/usr/bin/google-chrome',headless:true,args:['--no-sandbox']});
const page=await browser.newPage({viewport:{width:1440,height:1100}}),errors=[];page.on('pageerror',e=>errors.push(e.message));
try{
 await page.addInitScript(({frames})=>{
  window.bodyTest={commands:[],cursor:0,active:false};
  const meta=(session,enabled)=>`BODYMETA,1,123,0.11.42,${'a'.repeat(64)},${session},192,32,${enabled?1:0},1,${window.bodyTest.cursor},0\n`;
  Object.defineProperty(navigator,'serial',{configurable:true,value:{async requestPort(){let controller;
   return {getInfo(){return {usbVendorId:0x303a,usbProductId:0x1001};},async open(){},async close(){window.bodyTest.closed=true;},async setSignals(s){window.bodyTest.signals=s;},
    readable:new ReadableStream({start(c){controller=c;}}),writable:new WritableStream({write(bytes){const command=new TextDecoder().decode(bytes).trim();window.bodyTest.commands.push(command);let text;
     if(command==='system_status')text='Run requested: no\nOutput allowed: no\n';
     else if(command==='body_record status')text=meta(0,false);
     else if(command==='body_record start'){window.bodyTest.active=true;text=meta(1,true);}
     else if(command==='body_record stop'){window.bodyTest.active=false;text=meta(1,false);}
     else if(/^body_record 1:\d+$/.test(command)){const cursor=Number(command.split(':')[1]),rows=frames.filter(r=>Number(r.split(',')[3])>cursor).slice(0,24);window.bodyTest.cursor=rows.length?Number(rows.at(-1).split(',')[3]):cursor;text=rows.join('\n')+'\n'+`BODYEND,1,1,${window.bodyTest.cursor},150,${rows.length},0\n`;}
     else throw Error('Unexpected command '+command);
     const data=new TextEncoder().encode(text);controller.enqueue(data.slice(0,15));controller.enqueue(data.slice(15));
    }})};}}});
 },{frames});
 await page.goto(process.env.EXO_TEST_URL??'http://127.0.0.1:4174/exo');await page.waitForTimeout(1500);await page.locator('#exo-nav-live').click();
 assert.equal(await page.getByRole('radio',{name:/USB 九轴同步/}).count(),0);
 const scope=page.getByRole('region',{name:'IMU与髋同步波形',exact:true});
 await scope.locator('summary').filter({hasText:'IMU 同步采集与记录'}).click();
 await scope.getByRole('button',{name:'连接 USB 并开始同步记录',exact:true}).click();
 await scope.getByText('本次接收 149 帧',{exact:false}).waitFor({timeout:20000});
 assert.equal(await scope.getByRole('article').count(),8);
 assert.equal(await page.locator('[aria-labelledby=exo-nav-live] article:visible').count(),8);
 const layout=scope.getByLabel('同步波形布局',{exact:true});
 const title=await layout.locator('h3').first().innerText();
 await layout.getByRole('button',{name:`隐藏${title}`,exact:true}).click();
 assert.equal(await scope.getByRole('article').count(),7);
 assert.equal(await page.evaluate(()=>window.bodyTest.active),true,'hiding a USB plot must not stop recording');
 assert.equal(await page.evaluate(()=>window.bodyTest.commands.includes('body_record stop')),false);
 await layout.locator('summary').filter({hasText:'图表管理'}).click();
 await layout.getByRole('button',{name:'显示全部图表',exact:true}).click();
 assert.equal(await scope.getByRole('article').count(),8);
 await layout.locator('summary').filter({hasText:'图表管理'}).click();
 await scope.getByRole('button',{name:'返回蓝牙实时显示',exact:true}).click();
 assert.equal(await scope.getByRole('article',{name:'髋角度同步波形',exact:true}).count(),0);
 assert.equal(await scope.getByRole('article',{name:'IMU 加速度蓝牙波形'}).locator('path').count(),0);
 assert.equal(await page.evaluate(()=>window.bodyTest.active),true);
 assert.equal(await page.evaluate(()=>window.bodyTest.commands.includes('body_record stop')),false);
 await scope.getByRole('button',{name:'查看已有同步波形',exact:true}).click();
 assert.equal(await scope.getByRole('article').count(),8);
 assert.equal(await scope.getByRole('article',{name:'IMU 加速度同步波形'}).count(),0);
 await scope.getByRole('article',{name:'IMU 姿态角同步波形',exact:true}).getByText('60.00',{exact:true}).waitFor();
 assert.ok(await scope.getByRole('article',{name:'IMU 姿态角同步波形',exact:true}).locator('path').count()>0);
 await scope.getByRole('button',{name:'冻结同步显示（继续记录）'}).click();
 await scope.getByRole('button',{name:'停止并保存同步记录',exact:true}).click();
 await page.waitForFunction(()=>window.bodyTest.closed);
 await scope.locator('summary').filter({hasText:'同步逐帧追溯'}).click();
 await scope.getByText(/9007199254740993/).waitFor();
 const downloadPromise=page.waitForEvent('download');await scope.getByRole('button',{name:'导出同步 JSONL',exact:true}).click();const download=await downloadPromise;await download.saveAs(`${out}/record.jsonl`);
 const csvPromise=page.waitForEvent('download');await scope.getByRole('button',{name:'导出同步 CSV',exact:true}).click();await (await csvPromise).saveAs(`${out}/record.csv`);
 await scope.screenshot({path:`${out}/desktop.png`});
 await page.getByRole('heading',{name:'实时波形示波器'}).scrollIntoViewIfNeeded();
 await page.screenshot({path:`${out}/layout-desktop.png`});
 const commands=await page.evaluate(()=>window.bodyTest.commands);assert.ok(commands.every(c=>c==='system_status'||/^body_record (status|start|stop|1:\d+)$/.test(c)));assert.ok(commands.includes('body_record stop'));
 await page.reload();await page.waitForTimeout(1500);await page.locator('#exo-nav-live').click();
 const replay=page.getByRole('region',{name:'IMU与髋同步波形',exact:true});
 await replay.locator('summary').filter({hasText:'IMU 同步采集与记录'}).click();
 await replay.locator('summary').filter({hasText:'已保存的 IMU 同步记录'}).click();await replay.getByRole('button',{name:'回放同步记录',exact:true}).click();
 await replay.getByText('回放 149 帧',{exact:false}).waitFor();
 await replay.getByRole('slider',{name:'同步回放进度'}).fill('148');
 await replay.getByRole('button',{name:'同步上一帧',exact:true}).click();await replay.getByText(/帧 148 \/ 149/).waitFor();
 await replay.getByRole('button',{name:'播放同步回放',exact:true}).click();await replay.getByText(/帧 149 \/ 149/).waitFor();
 await replay.getByLabel('选择 IMU 同步记录文件').setInputFiles(`${out}/record.csv`);await replay.getByText(/帧 1 \/ 149/).waitFor();
 await page.setViewportSize({width:390,height:844});await page.getByRole('heading',{name:'实时波形示波器'}).scrollIntoViewIfNeeded();await page.screenshot({path:`${out}/mobile.png`});
 assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=window.innerWidth+1),'mobile has no horizontal overflow');
 assert.deepEqual(errors,[]);await writeFile(`${out}/result.json`,JSON.stringify({passed:true,frames:149,charts:8,commands,errors},null,2));
 console.log('PASS browser USB stream, gaps, 8 synchronized charts, IndexedDB reload, JSONL/CSV export, CSV import and frame playback, mobile');
}catch(e){await writeFile(`${out}/failure.txt`,JSON.stringify({error:String(e),errors,text:await page.locator('body').innerText()},null,2));await page.screenshot({path:`${out}/failure.png`});throw e;}finally{await browser.close();}
