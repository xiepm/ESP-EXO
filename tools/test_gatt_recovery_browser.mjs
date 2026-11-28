// Isolated browser + simulated GATT only; never requests physical hardware.
// EXO_PLAYWRIGHT_MODULE may point to a bundled playwright module.
import assert from 'node:assert/strict';
import { mkdir, writeFile } from 'node:fs/promises';
const { chromium } = await import(process.env.EXO_PLAYWRIGHT_MODULE ?? 'playwright');
const browser = await chromium.launch({executablePath:process.env.CHROME_PATH ?? '/usr/bin/google-chrome', headless:true, args:['--no-sandbox']});
const evidence = [];
try {
  for (const scenario of ['standing','busy','lost-notify','stale-opcode','internal-error','write-error','sync-write-error','silent-response','optional-transport-error','notify-error']) {
    const context = await browser.newContext();
    const page = await context.newPage();
    const errors = []; page.on('pageerror', error => errors.push(error.message));
    await page.addInitScript(({scenario}) => {
      const hex = s => Uint8Array.from(s.split(' ').map(x => parseInt(x,16)));
      const frames = {
        1:'01 81 01 0C 01 01 00 09 00 3F 00 14 78 56 34 12',
        2:'01 82 01 0A 01 00 01 00 00 00 00 00 00 00',
        3:'01 83 01 0D 00 3F 01 00 00 00 00 00 00 00 00 01 00',
        4:'01 84 01 05 06 00 01 00 01',
        5:'01 85 01 0F 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00',
        6:'01 86 01 10 01 01 00 00 04 00 FF FF FF FF FF FF 00 00 0A 00',
        7:'01 87 01 10 01 02 02 11 02 01 07 1E 28 3F 00 09 03 00 0F 00',
      };
      window.bleTest = {writes:[],connections:0,scenario};
      class Characteristic extends EventTarget {
        async startNotifications() {
          if(scenario==='notify-error'&&!window.bleTest.failed){window.bleTest.failed=true;throw new DOMException('GATT operation failed for unknown reason.','NetworkError');}
          return this;
        }
        async stopNotifications() { return this; }
        async writeValueWithResponse(buffer) {
          const request = [...new Uint8Array(buffer)];
          window.bleTest.writes.push(request);
          const [version,opcode,id] = request;
          if (!frames[opcode]) throw Error('Unexpected hardware command: '+opcode);
          if(window.bleTest.failNext&&opcode===1) {
            if(scenario==='silent-response')return;
            window.bleTest.failNext=false;
            throw new DOMException('GATT operation failed for unknown reason.','NetworkError');
          }
          const matches = window.bleTest.writes.filter(w=>w[1]===opcode);
          if (opcode===6 && scenario==='lost-notify' && matches.length===1) return;
          let reply=hex(frames[opcode]); reply[2]=id;
          if (opcode===3 || opcode===5) reply[4]=request[4];
          if (opcode===6 && scenario==='busy' && matches.length===1)
            reply=Uint8Array.of(version,opcode|128,id,4,0x11,1,0,0);
          if (opcode===6 && scenario==='internal-error')
            reply=Uint8Array.of(version,opcode|128,id,4,0x13,1,0,0);
          if (opcode===6 && scenario==='stale-opcode') {
            const stale=hex(frames[2]); stale[2]=id;
            response.value=new DataView(stale.buffer);
            response.dispatchEvent(new Event('characteristicvaluechanged'));
          }
          // Intentionally deliver Notify before write completion too.
          response.value=new DataView(reply.buffer);
          response.dispatchEvent(new Event('characteristicvaluechanged'));
        }
      }
      const command=new Characteristic(), response=new Characteristic();
      if(scenario==='sync-write-error') {
        const original=command.writeValueWithResponse.bind(command);
        command.writeValueWithResponse=buffer=>{
          if(window.bleTest.failNext&&new Uint8Array(buffer)[1]===1){window.bleTest.failNext=false;throw new DOMException('GATT synchronous failure','NetworkError');}
          return original(buffer);
        };
      }
      let discovering=false;
      const service={async getCharacteristic(uuid){
        if(discovering)throw new Error('Concurrent GATT discovery');
        discovering=true;await new Promise(r=>setTimeout(r,20));discovering=false;
        if(uuid.startsWith('f7a10002'))return command;
        if(uuid.startsWith('f7a10003'))return response;
        if(scenario==='optional-transport-error'&&!window.bleTest.failed){window.bleTest.failed=true;throw new DOMException('GATT operation failed for unknown reason.','NetworkError');}
        throw new DOMException('No optional telemetry on this simulated v1 device','NotFoundError');
      }};
      const device=new EventTarget();device.id='simulated-exo';device.name='ESP-EXO';
      device.gatt={connected:false,async connect(){this.connected=true;window.bleTest.connections++;return this;},
        async getPrimaryService(){return service;},
        disconnect(){this.connected=false;device.dispatchEvent(new Event('gattserverdisconnected'));}};
      window.bleTest.disconnect=()=>device.gatt.disconnect();
      Object.defineProperty(navigator,'bluetooth',{configurable:true,value:{async requestDevice(){return device;}}});
    }, {scenario});
    await page.goto(process.env.EXO_TEST_URL ?? 'http://127.0.0.1:4173/exo');
    await page.getByRole('button',{name:'选择 ESP-EXO',exact:true}).click();
    if(['optional-transport-error','notify-error'].includes(scenario)) {
      await page.getByRole('button',{name:'重试已选设备',exact:true}).waitFor();
      await page.waitForFunction(()=>document.querySelector('[role=alert]')?.textContent.includes('失败'));
      assert.equal(await page.getByRole('button',{name:'刷新全部状态',exact:true}).isDisabled(),true);
      await page.getByRole('button',{name:'重试已选设备',exact:true}).click();
      await page.waitForFunction(()=>!Array.from(document.querySelectorAll('button')).find(b=>b.textContent.trim()==='刷新全部状态')?.disabled);
      assert.equal(await page.evaluate(()=>window.bleTest.connections),2);
    } else if(scenario==='internal-error') {
      await page.waitForFunction(()=>document.body.innerText.includes('设备读取 gaitStatus 失败：INTERNAL_ERROR'));
      assert.equal(await page.getByRole('button',{name:'刷新全部状态',exact:true}).isDisabled(),true);
    } else {
      await page.waitForFunction(()=>!Array.from(document.querySelectorAll('button')).find(b=>b.textContent.trim()==='刷新全部状态')?.disabled,{},{timeout:15000});
      if(['write-error','sync-write-error','silent-response'].includes(scenario)) {
        await page.evaluate(()=>window.bleTest.failNext=true);
        await page.getByRole('button',{name:'刷新全部状态',exact:true}).click();
        await page.waitForFunction(()=>document.querySelector('[role=alert]')?.textContent.includes('已释放'),{},{timeout:15000});
        assert.equal(await page.getByRole('button',{name:'刷新全部状态',exact:true}).isDisabled(),true);
        assert.equal(await page.getByRole('button',{name:'断开连接',exact:true}).count(),0,'failed GATT must not remain connected in UI');
        const count=await page.evaluate(()=>window.bleTest.writes.length);
        await page.waitForTimeout(1100);
        assert.equal(await page.evaluate(()=>window.bleTest.writes.length),count,'retired session must not keep polling');
        await page.evaluate(()=>window.bleTest.failNext=false);
        await page.getByRole('button',{name:'重试已选设备',exact:true}).click();
        await page.waitForFunction(()=>!Array.from(document.querySelectorAll('button')).find(b=>b.textContent.trim()==='刷新全部状态')?.disabled);
        assert.equal(await page.evaluate(()=>window.bleTest.connections),2);
      }
      const writes=await page.evaluate(()=>window.bleTest.writes);
      const gait=writes.filter(w=>w[1]===6);
      if(scenario==='busy')assert.notEqual(gait[0][2],gait[1][2]);
      if(scenario==='lost-notify')assert.deepEqual(gait[0],gait[1]);
      if(scenario==='stale-opcode')assert.equal(new Set(gait.map(w=>w[2])).size,gait.length);
      if(scenario==='standing'){
        await page.evaluate(()=>window.bleTest.disconnect());
        await page.getByRole('button',{name:'重试已选设备',exact:true}).click();
        await page.waitForFunction(()=>!Array.from(document.querySelectorAll('button')).find(b=>b.textContent.trim()==='刷新全部状态')?.disabled);
        assert.equal(await page.evaluate(()=>window.bleTest.connections),2);
      }
    }
    assert.deepEqual(errors,[]);
    const writes=await page.evaluate(()=>window.bleTest.writes);
    assert.ok(writes.every(w=>w[1]>=1&&w[1]<=7),'connection/retry only issued reads');
    evidence.push({scenario,pass:true,writes});
    console.log('PASS simulated BLE browser:',scenario);
    await context.close();
  }
  await mkdir('output/web-ui-gatt',{recursive:true});
  await writeFile('output/web-ui-gatt/browser-results.json',JSON.stringify(evidence,null,2));
} finally {await browser.close();}
