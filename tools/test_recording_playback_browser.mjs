/** Real browser smoke test against the local console; owns an isolated profile, no devices. */
import assert from 'node:assert/strict';
import {mkdtemp,readFile,writeFile,mkdir,rm} from 'node:fs/promises';
import {tmpdir} from 'node:os';
import {join,resolve} from 'node:path';
import {spawn} from 'node:child_process';
const url=process.env.EXO_TEST_URL??'http://127.0.0.1:4173/exo';
const out=resolve('output/recording-playback-browser');await mkdir(out,{recursive:true});
const profile=await mkdtemp(join(tmpdir(),'exo-replay-browser-'));
const sample=n=>({webSession:1,streamSequence:2,sampleSequence:n,timestampMs:1000+n*100,
 receivedIsoTime:new Date(Date.UTC(2026,10,19)+n*100).toISOString(),receivedChannelMask:67,outputAllowed:false,
 realOutputEnabled:false,systemState:1,droppedSincePrevious:false,activationEpochLow16:0,
 leftPositionDeg:20*Math.sin(n/8),rightPositionDeg:15*Math.cos(n/8),leftVelocityDegS:1,rightVelocityDegS:2,
 leftMotorTorqueNm:null,rightMotorTorqueNm:null,leftPhasePercent:null,rightPhasePercent:null,
 leftAssistSuggestionNm:null,rightAssistSuggestionNm:null,leftConfidencePercent:null,
 rightConfidencePercent:null,leftAppliedTorqueNm:0,rightAppliedTorqueNm:0});
const samples=Array.from({length:101},(_,n)=>sample(n));
const meta={id:'replay-browser-fixture',schema:2,startedAt:'2026-11-19T00:00:00.000Z',endedAt:'2026-11-19T00:00:10.000Z',
 endReason:'browser fixture',count:samples.length,context:{},events:[{type:'wearer_motion_marker',hostTime:sample(50).receivedIsoTime,value:{state:'legs_still'}}]};
const input=join(profile,'fixture.jsonl');
await writeFile(input,[JSON.stringify({type:'session',...meta}),...samples.map(p=>JSON.stringify({type:'sample',...p}))].join('\n'));
const bad=join(profile,'bad.csv');await writeFile(bad,'invalid');
const child=spawn(process.env.CHROME_BIN??'google-chrome',['--headless=new','--disable-gpu','--no-first-run','--no-default-browser-check',
 `--user-data-dir=${profile}`,'--remote-debugging-port=0','about:blank'],{stdio:'ignore'});
let ws;const exceptions=[];
const sleep=ms=>new Promise(r=>setTimeout(r,ms));
try {
 let port;
 for(let i=0;i<100;i++){try{port=Number((await readFile(join(profile,'DevToolsActivePort'),'utf8')).split('\n')[0]);break;}catch{await sleep(100);}}
 assert.ok(port,'owned browser ready');
 const targets=await(await fetch(`http://127.0.0.1:${port}/json/list`)).json();
 ws=new WebSocket(targets.find(t=>t.type==='page').webSocketDebuggerUrl);
 await new Promise((r,j)=>{ws.onopen=r;ws.onerror=j;});
 const pending=new Map();let next=0;
 ws.onmessage=e=>{const m=JSON.parse(e.data);if(m.method==='Runtime.exceptionThrown')exceptions.push(m.params.exceptionDetails);const p=pending.get(m.id);if(p){pending.delete(m.id);m.error?p.reject(Error(JSON.stringify(m.error))):p.resolve(m.result);}};
 function send(method,params={}){return new Promise((resolve,reject)=>{const id=++next,t=setTimeout(()=>{pending.delete(id);reject(Error('timeout '+method));},20000);pending.set(id,{resolve:v=>{clearTimeout(t);resolve(v);},reject:e=>{clearTimeout(t);reject(e);}});ws.send(JSON.stringify({id,method,params}));});}
 async function evaluate(expression){const r=await send('Runtime.evaluate',{expression,awaitPromise:true,returnByValue:true});if(r.exceptionDetails)throw Error(JSON.stringify(r.exceptionDetails));return r.result.value;}
 async function until(expression){for(let i=0;i<100;i++){if(await evaluate(expression))return;await sleep(100);}throw Error('not ready: '+expression);}
 const visibleButtons=`[...document.querySelectorAll('button')].filter(e=>e.getClientRects().length)`;
 const click=label=>evaluate(`${visibleButtons}.find(e=>e.textContent.trim()===${JSON.stringify(label)})?.click()`);
 async function upload(file){const d=await send('DOM.getDocument');const n=await send('DOM.querySelector',{nodeId:d.root.nodeId,selector:'input[aria-label="选择回放记录文件"]'});await send('DOM.setFileInputFiles',{nodeId:n.nodeId,files:[file]});}
 const position=()=>evaluate(`Number(document.querySelector('input[aria-label="回放进度"]')?.value)`);
 async function range(value){await evaluate(`(()=>{const e=document.querySelector('input[aria-label="回放进度"]');Object.getOwnPropertyDescriptor(HTMLInputElement.prototype,'value').set.call(e,${value});e.dispatchEvent(new Event('input',{bubbles:true}));e.dispatchEvent(new Event('change',{bubbles:true}));})()`);await sleep(100);}
 await send('Runtime.enable');await send('Page.enable');await send('Emulation.setDeviceMetricsOverride',{width:1440,height:1000,deviceScaleFactor:1,mobile:false});
 await send('Page.navigate',{url});
 await until(`!!document.querySelector('#exo-nav-live')`);await sleep(800);
 await evaluate(`document.querySelector('#exo-nav-live').click()`);
 await until(`!!document.querySelector('.exo-panel:not([hidden]) .exo-playback')`);
 await upload(input);await until(`document.querySelector('.exo-playback-filename')?.textContent.includes('101')`);
 assert.equal(await position(),0);
 await range(5);assert.equal(await position(),5);
 assert.ok(await evaluate(`document.querySelectorAll('[aria-label="左右髋记录回放示波器"] path').length>0`));
 await click('播放回放');await sleep(450);assert.ok(await position()>5.2);
 await click('暂停回放');const paused=await position();await sleep(200);assert.equal(await position(),paused);
 await click('下一帧');assert.ok(await position()>paused);
 await click('上一帧');assert.ok(await position()<=paused);
 await click('00:05.00 · 双腿已停住');assert.equal(await position(),5);
 await evaluate(`(()=>{const e=document.querySelector('select[aria-label="回放速度"]');e.value='4';e.dispatchEvent(new Event('change',{bubbles:true}));})()`);
 await range(9.8);await click('播放回放');await until(`document.querySelector('output[aria-label="回放时间"]')?.textContent.includes('已到结尾')`);
 assert.equal(await position(),10);await click('重新播放');await sleep(150);assert.ok(await position()<2);
 await evaluate(`document.querySelector('#exo-nav-records').click()`);await sleep(150);const hiddenPosition=await position();await sleep(200);assert.equal(await position(),hiddenPosition);
 await evaluate(`document.querySelector('#exo-nav-live').click()`);await click('回到开头');assert.equal(await position(),0);
 await upload(bad);await until(`document.querySelector('.exo-playback [role="alert"]')?.textContent.includes('导入失败')`);
 assert.equal(await evaluate(`document.querySelector('.exo-playback-filename').textContent.includes('fixture.jsonl')`),true);
 // Seed saved history in this browser's isolated IndexedDB, then verify UI load after reload.
 await evaluate(`(async()=>{const req=indexedDB.open('esp-exo-walking-recordings',2);await new Promise((r,j)=>{req.onsuccess=r;req.onerror=j;});const db=req.result,tx=db.transaction(['sessions','samples'],'readwrite');tx.objectStore('sessions').put(${JSON.stringify(meta)});for(const [ordinal,sample] of ${JSON.stringify(samples)}.entries())tx.objectStore('samples').put({id:${JSON.stringify(meta.id)},key:String(ordinal),ordinal,sample});await new Promise((r,j)=>{tx.oncomplete=r;tx.onerror=j;});db.close();})()`);
 await send('Page.reload');await until(`!!document.querySelector('#exo-nav-records')`);await sleep(800);
 await evaluate(`document.querySelector('#exo-nav-records').click();document.querySelector('.exo-panel:not([hidden]) details').open=true`);
 await until(`${visibleButtons}.some(e=>e.textContent.trim()==='回放')`);await click('回放');
 await until(`document.querySelector('.exo-playback-filename')?.textContent.includes('本地记录')`);
 assert.equal(await evaluate(`document.querySelector('#exo-nav-live').getAttribute('aria-current')`),'page');
 if(process.argv[2]){await upload(resolve(process.argv[2]));await until(`document.querySelector('.exo-playback-filename')?.textContent.includes('388')`);await range(15);}
 else await range(7);
 await evaluate(`document.querySelector('.exo-playback').scrollIntoView({block:'start'})`);await sleep(200);
 const shot=await send('Page.captureScreenshot',{format:'png'});await writeFile(join(out,'desktop.png'),Buffer.from(shot.data,'base64'));
 await send('Emulation.setDeviceMetricsOverride',{width:390,height:844,deviceScaleFactor:1,mobile:true});await sleep(200);
 assert.ok(await evaluate(`document.querySelector('.exo-playback').getBoundingClientRect().width<=390`));
 await evaluate(`document.querySelector('.exo-playback').scrollIntoView({block:'start'})`);
 const mobile=await send('Page.captureScreenshot',{format:'png'});await writeFile(join(out,'mobile.png'),Buffer.from(mobile.data,'base64'));
 await click('退出回放，显示实时波形');assert.equal(await evaluate(`document.querySelector('[aria-label="左右髋记录回放示波器"]')===null`),true);
 assert.ok(await evaluate(`!!document.querySelector('[aria-label="左右髋实时示波器"]')`));
 assert.deepEqual(exceptions,[]);
 await writeFile(join(out,'result.json'),JSON.stringify({pass:true,hardwareActions:[],checks:['JSONL import','play/pause','seek','frame step','marker jump','4x/end/restart','pause on tab switch','malformed import preserves old data','IndexedDB saved replay','exit to live','mobile width','no runtime exceptions']},null,2));
 console.log('PASS browser playback import, transport, saved history, isolation, desktop/mobile');
 await send('Browser.close').catch(()=>{});
} finally {ws?.close();child.kill();await sleep(150);await rm(profile,{recursive:true,force:true}).catch(()=>{});}
