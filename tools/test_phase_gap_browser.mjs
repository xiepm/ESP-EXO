import assert from 'node:assert/strict';
import {mkdir,writeFile} from 'node:fs/promises';
import {chromium} from '/home/xpm/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright/index.mjs';
const out='output/phase-gap-20261128-083221/browser';await mkdir(out,{recursive:true});
const browser=await chromium.launch({executablePath:'/usr/bin/google-chrome',headless:true,args:['--no-sandbox']});
const page=await browser.newPage({viewport:{width:1440,height:1080}}),errors=[];
page.on('pageerror',e=>errors.push(e.message));
try{
 await page.goto(process.env.EXO_TEST_URL??'http://127.0.0.1:4181/exo');
 await page.locator('#exo-nav-live').click();
 await page.getByLabel('选择回放记录文件').setInputFiles('/home/xpm/Downloads/exo-walk-2026-11-28T08-32-21.485Z-9f383144.csv');
 await page.waitForFunction(()=>document.querySelector('.exo-playback-filename')?.textContent.includes('667'));
 const seek=async value=>{
  await page.getByLabel('回放进度').evaluate((el,v)=>{Object.getOwnPropertyDescriptor(HTMLInputElement.prototype,'value').set.call(el,String(v));el.dispatchEvent(new Event('input',{bubbles:true}));el.dispatchEvent(new Event('change',{bubbles:true}));},value);
  await page.waitForFunction(v=>Number(document.querySelector('input[aria-label="回放进度"]')?.value)===v,value);
 };
 await seek(37.51);
 const chart=page.getByRole('article',{name:'步态相位 · 内部估计波形',exact:true});
 await chart.waitFor();
 await page.waitForFunction(()=>document.querySelector('article[aria-label="步态相位 · 内部估计波形"]')?.textContent.includes('左复位'));
 assert.ok(await chart.locator('path:not([stroke-dasharray])').count()>0);
 assert.ok(await chart.locator('path[stroke-dasharray]').count()>0);
 assert.ok(await chart.locator('circle title').filter({hasText:'采样 378：2.38%'}).count()===1);
 assert.ok(await chart.locator('circle title').filter({hasText:'采样 379：11.78%'}).count()===1);
 assert.ok(await chart.locator('circle title').filter({hasText:'左采样 380'}).count()===0);
 await chart.screenshot({path:out+'/internal-phase.png'});
 await page.getByRole('article',{name:'步态相位 · A 时间法波形',exact:true}).scrollIntoViewIfNeeded();
 await page.screenshot({path:out+'/recorded-window.png'});
 await seek(31.51);
 await page.waitForFunction(()=>document.querySelector('article[aria-label="步态相位 · 内部估计波形"]')?.textContent.includes('复位后重捕获'));
 await seek(31.41);
 await page.waitForFunction(()=>document.querySelector('article[aria-label="步态相位 · 内部估计波形"]')?.textContent.includes('有效内部估计'));
 await page.setViewportSize({width:390,height:844});
 await chart.scrollIntoViewIfNeeded();await chart.screenshot({path:out+'/mobile.png'});
 assert.ok(await chart.evaluate(e=>e.getBoundingClientRect().width<=390));
 assert.deepEqual(errors,[]);
 await writeFile(out+'/result.json',JSON.stringify({pass:true,frames:667,hardwareActions:[],checks:['original CSV import','actual 2.38 and 11.78 samples retained','no point during reset','valid/prediction differentiated','reset marker and reason','seek current state','mobile layout','no JS errors']},null,2));
 console.log('PASS original 667-frame recording: phase states, real points, reset marker, desktop/mobile; no hardware actions');
}finally{await browser.close();}
