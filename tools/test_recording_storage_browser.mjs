/** Real Chromium IndexedDB migration, incremental writes and retry. No hardware. */
import assert from 'node:assert/strict';
import {mkdir,writeFile} from 'node:fs/promises';
import {build} from '../web-bluetooth-console/node_modules/esbuild/lib/main.js';
import {chromium} from '/home/xpm/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright/index.mjs';
const out='output/web-long-recording-0.11.35-fix1';await mkdir(out,{recursive:true});
const bundle=await build({entryPoints:['web-bluetooth-console/lib/exo-walk-recording.ts'],bundle:true,write:false,format:'iife',globalName:'walkLib',platform:'browser'});
const browser=await chromium.launch({executablePath:'/usr/bin/google-chrome',headless:true,args:['--no-sandbox']});
try {
 const page=await browser.newPage(),errors=[];page.on('pageerror',e=>errors.push(e.message));
 await page.route('**/storage-test',r=>r.fulfill({contentType:'text/html',body:'<title>Isolated storage test</title>'}));
 await page.goto('http://127.0.0.1:4184/storage-test');
 await page.evaluate(()=>new Promise((resolve,reject)=>{
  const r=indexedDB.open('esp-exo-walking-recordings',2);
  r.onupgradeneeded=()=>{const db=r.result;db.createObjectStore('sessions',{keyPath:'id'});for(const name of ['samples','diagnostics'])db.createObjectStore(name,{keyPath:['id','key']}).createIndex('session','id');};
  r.onsuccess=()=>{const db=r.result,tx=db.transaction('sessions','readwrite');tx.objectStore('sessions').put({id:'legacy',startedAt:'2026-11-22',endedAt:null,endReason:null,count:0,schema:2,context:{legacy:true},events:[{hostTime:'2026-11-22',type:'device_state',value:{before:true}}]});tx.oncomplete=()=>{db.close();resolve();};};r.onerror=()=>reject(r.error);
 }));
 await page.addScriptTag({content:bundle.outputFiles[0].text});
 const result=await page.evaluate(async()=>{
  const lib=window.walkLib,legacy=await lib.readRecordingMeta('legacy');
  const stats={sessionWrites:0,eventWrites:0,maxSessionBytes:0,maxEmbeddedEvents:0};
  const put=IDBObjectStore.prototype.put;let abortNext=false;
  IDBObjectStore.prototype.put=function(value,...args){
   if(this.name==='sessions'){stats.sessionWrites++;stats.maxSessionBytes=Math.max(stats.maxSessionBytes,JSON.stringify(value).length);stats.maxEmbeddedEvents=Math.max(stats.maxEmbeddedEvents,value.events.length);}
   if(this.name==='events'){stats.eventWrites++;if(abortNext){abortNext=false;queueMicrotask(()=>this.transaction.abort());}}
   return put.call(this,value,...args);
  };
  const r=new lib.WalkRecorder('long',{firmware:'0.11.35'});
  for(let n=0;n<1500;n++){
   r.note('device_state',{n,details:'x'.repeat(2048)});
   r.accept({webSession:1,streamSequence:1,sampleSequence:n,timestampMs:n*100,receivedIsoTime:new Date().toISOString()});
   await r.flush();
  }
  const beforeRetry={...stats};
  r.note('wearer_motion_marker',{state:'legs_still'});abortNext=true;
  let rejected=false;try{await r.flush();}catch{rejected=true;}
  const failed=await lib.readRecordingMeta('long');
  const pending=r.flush();r.note('during_save',{preserved:true});await pending;
  const first=await lib.readRecordingMeta('long');await r.flush();
  r.end('test complete');await r.flush();
  const final=await lib.readRecordingMeta('long'),summaries=await lib.listRecordings(false),all=await lib.listRecordings();
  const samples=await lib.readRecordingSamples('long');
  return {legacy,beforeRetry,rejected,failedEvents:failed.events.length,firstEvents:first.events.length,
   finalEvents:final.events.length,lastEvents:final.events.slice(-2),ended:final.endReason,allEvents:all.find(m=>m.id==='long').events.length,
   summariesHaveEvents:summaries.some(m=>m.events.length),rows:samples.length};
 });
 assert.equal(result.legacy.events[0].value.before,true);
 assert.equal(result.beforeRetry.eventWrites,1500);assert.equal(result.beforeRetry.maxEmbeddedEvents,0);
 assert.ok(result.beforeRetry.maxSessionBytes<1000);assert.equal(result.rejected,true);assert.equal(result.failedEvents,1500);
 assert.equal(result.firstEvents,1501);assert.equal(result.finalEvents,1502);assert.equal(result.allEvents,1502);
 assert.equal(result.summariesHaveEvents,false);assert.equal(result.rows,1500);assert.equal(result.ended,'test complete');
 assert.equal(result.lastEvents[1].type,'during_save');assert.deepEqual(errors,[]);
 await writeFile(out+'/storage-test.json',JSON.stringify({pass:true,...result},null,2));console.log(JSON.stringify(result));
}finally{await browser.close();}
