/** Real UI and IndexedDB checks in an isolated browser; no BLE/USB devices. */
import assert from 'node:assert/strict';
import {mkdir,writeFile,readFile} from 'node:fs/promises';
import {build} from '../web-bluetooth-console/node_modules/esbuild/lib/main.js';
import {chromium} from '/home/xpm/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright/index.mjs';
const out='output/ui-recording-integration';await mkdir(out,{recursive:true});
const fixture=await build({stdin:{contents:`export * from './web-bluetooth-console/lib/exo-walk-recording.ts'; export * from './web-bluetooth-console/lib/exo-gait-history.ts';`,resolveDir:process.cwd()},bundle:true,write:false,format:'iife',globalName:'recordingFixture',platform:'browser'});
const browser=await chromium.launch({executablePath:'/usr/bin/google-chrome',headless:true,args:['--no-sandbox']});
const context=await browser.newContext({viewport:{width:1440,height:1000},acceptDownloads:true});
const page=await context.newPage(),errors=[];page.on('pageerror',e=>errors.push(e.message));
const nav=async id=>{await page.locator(`#exo-nav-${id}`).click();};
const current=()=>page.locator('.exo-panel:not([hidden])');
try {
 await page.goto(process.env.EXO_TEST_URL??'http://127.0.0.1:4173/exo');
 await page.locator('#exo-nav-live').waitFor();
 assert.equal(await page.locator('[aria-label="电机反馈与CAN诊断"]').count(),0);
 await page.screenshot({path:out+'/connection.png'});
 await nav('settings');
 for(const text of ['左右电机详情与穿戴调试选项','单侧校准与清除零位'])assert.equal(await page.getByText(text,{exact:true}).count(),0);
 await nav('motion');
 for(const text of ['AFO工程调试与日志（可选）','高级助力参数与设备门禁','基础控制与工程调试'])assert.equal(await page.getByText(text,{exact:true}).count(),0);
 await page.screenshot({path:out+'/motion.png',fullPage:true});
 await nav('live');
 assert.equal(await page.locator('[aria-label="电机反馈与CAN诊断"]').count(),0);
 for(const text of ['AFO相位与助力方向','LEFT 左髋','阶段 9 · 传感快照'])assert.equal(await current().getByRole('heading',{name:text,exact:true}).count(),0);
 await page.addScriptTag({content:fixture.outputFiles[0].text});
 const ids=await page.evaluate(async()=>{
  const lib=window.recordingFixture;
  const r=new lib.WalkRecorder('ui-waveform',{info:{firmware:[0,11,38]}});r.meta.startedAt='2026-11-24T01:00:00.000Z';
  for(let n=0;n<=100;n++)r.accept({webSession:1,streamSequence:2,sampleSequence:n,timestampMs:1000+n*100,
   receivedIsoTime:new Date(Date.parse(r.meta.startedAt)+n*100).toISOString(),receivedChannelMask:67,outputAllowed:false,
   realOutputEnabled:false,systemState:1,droppedSincePrevious:false,activationEpochLow16:0,
   leftPositionDeg:20*Math.sin(n/8),rightPositionDeg:15*Math.cos(n/8),leftVelocityDegS:1,rightVelocityDegS:2,
   leftMotorTorqueNm:null,rightMotorTorqueNm:null,leftPhasePercent:null,rightPhasePercent:null,
   leftAssistSuggestionNm:null,rightAssistSuggestionNm:null,leftConfidencePercent:null,
   rightConfidencePercent:null,leftAppliedTorqueNm:0,rightAppliedTorqueNm:0});
  r.end('浏览器保存联动测试');await r.flush();
  let record=lib.createGaitRecord('ui-snapshot','2026-11-23T01:00:00Z','0.11.38','0x00000001','observation');
  const points=Array.from({length:6},(_,index)=>({recordId:record.id,index,receivedIso:new Date(Date.parse(record.startedIso)+index*1000).toISOString(),systemState:1,
   leftAngleDeg:index===2?null:index,rightAngleDeg:-index,leftVelocityDegS:2,rightVelocityDegS:null,leftPhasePercent:null,rightPhasePercent:20,
   cadenceSpm:null,confidencePercent:35,gaitValid:false,qualityFlags:4,leftFeedbackAgeMs:2,rightFeedbackAgeMs:3,gaitAgeMs:5,assistExecution:'DISABLED',leftAssistPercent:0,rightAssistPercent:0}));
  for(const point of points)record=lib.appendGaitPoint(record,point);
  await lib.importGaitBundle({schemaVersion:1,record,points});
  return [r.meta.id,record.id];
 });
 await page.getByRole('button',{name:'查看已保存的数据记录',exact:true}).click();
 const wave=page.locator(`[data-record-id="${ids[0]}"]`),old=page.locator(`[data-record-id="${ids[1]}"]`);
 await wave.waitFor();await old.waitFor();assert.equal(await page.locator('.exo-record-row').count(),2);
 await page.screenshot({path:out+'/records-desktop.png',fullPage:true});
 const downloadPromise=page.waitForEvent('download');await wave.getByRole('button',{name:'下载 CSV',exact:true}).click();
 const download=await downloadPromise;await download.saveAs(out+'/export.csv');assert.ok((await readFile(out+'/export.csv','utf8')).includes('leftPositionDeg'));
 await wave.getByRole('button',{name:'查看记录',exact:true}).click();await page.locator('.exo-playback-filename').waitFor();
 assert.equal(await page.locator('#exo-nav-live').getAttribute('aria-current'),'page');
 assert.ok((await page.locator('.exo-playback-filename').innerText()).includes('101'));
 await page.getByRole('button',{name:'播放回放',exact:true}).click();await page.waitForTimeout(400);
 const position=()=>page.locator('[aria-label="回放进度"]').inputValue();assert.ok(Number(await position())>0);
 await page.getByRole('button',{name:'暂停回放',exact:true}).click();const paused=await position();await page.waitForTimeout(150);assert.equal(await position(),paused);
 await page.getByRole('button',{name:'查看已保存的数据记录',exact:true}).click();await old.getByRole('button',{name:'查看记录',exact:true}).click();
 await page.waitForFunction(()=>document.querySelector('.exo-playback-filename')?.textContent.includes('步态快照'));
 assert.ok((await page.locator('.exo-playback').innerText()).includes('主机接收时间'));
 assert.ok((await page.locator('.exo-playback').innerText()).includes('此通道未记录'));
 await page.screenshot({path:out+'/legacy-playback.png'});
 await page.getByRole('button',{name:'退出回放，显示实时波形',exact:true}).click();assert.equal(await page.locator('[aria-label="左右髋记录回放示波器"]').count(),0);
 await nav('records');await page.getByLabel('记录日期',{exact:true}).fill('2026-11-24');assert.equal(await page.locator('.exo-record-row').count(),1);
 await page.getByRole('button',{name:'全部日期',exact:true}).click();assert.equal(await page.locator('.exo-record-row').count(),2);
 await page.reload();await nav('records');await wave.waitFor();await old.waitFor();
 await page.setViewportSize({width:390,height:844});await page.screenshot({path:out+'/records-mobile.png',fullPage:true});
 assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1));
 await wave.getByRole('button',{name:'查看记录',exact:true}).click();await page.waitForFunction(()=>document.querySelector('.exo-playback-filename')?.textContent.includes('101'));
 assert.ok(await page.locator('.exo-playback').evaluate(e=>e.getBoundingClientRect().width<=390));
 assert.deepEqual(errors,[]);
 await writeFile(out+'/browser-result.json',JSON.stringify({pass:true,hardwareActions:[],checks:['removed sections','actual recorder save to shared list without reload','snapshot library compatibility','shared replay navigation','play/pause','export CSV','host-clock labeling','missing-channel preservation','date filter','refresh persistence','mobile layout','no runtime exceptions']},null,2));
 console.log('PASS: shared save/list/replay/export, legacy snapshots, simplified UI, desktop/mobile');
}finally{await browser.close();}
