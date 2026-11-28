import type {SerialPortLike} from './exo-usb-diagnostics.ts';
import {parseBodyFrame,parseBodyMeta,type BodyFrame,type BodyMeta} from './exo-body-record.ts';
/** One outstanding bounded command; only diagnostic recorder writes. */
export class BodyUsbReader {
 private reader?:ReadableStreamDefaultReader<Uint8Array>;private writer?:WritableStreamDefaultWriter<Uint8Array>;
 private pump?:Promise<void>;private loopTask?:Promise<void>;private opened=false;private closing=false;private owned=false;private failed=false;private identitySeen=false;
 private pending?:{lines:string[];finish:(line:string,lines:string[])=>boolean;resolve:(lines:string[])=>void;reject:(error:Error)=>void};
 private cursor=0;meta?:BodyMeta;
 private port:SerialPortLike;private receive:(frame:BodyFrame)=>void;private stopped:(reason:string)=>void;private expectedBoot?:number;
 constructor(port:SerialPortLike,receive:(frame:BodyFrame)=>void,stopped:(reason:string)=>void,expectedBoot?:number){this.port=port;this.receive=receive;this.stopped=stopped;this.expectedBoot=expectedBoot;}
 private async query(command:string,finish:(line:string,lines:string[])=>boolean):Promise<string[]> {
  if(!/^(system_status|body_record (status|start|stop|\d+:\d+))$/.test(command)||this.pending)throw Error('同步记录命令冲突');
  let timer:ReturnType<typeof setTimeout>|undefined;
  const response=new Promise<string[]>((resolve,reject)=>{this.pending={lines:[],finish,resolve,reject};timer=setTimeout(()=>reject(Error('IMU 同步响应超时：请核对固件是否支持第四批协议')),4000);});
  try {const [,lines]=await Promise.all([this.writer!.write(new TextEncoder().encode(command+'\r')),response]);return lines;}
  finally {clearTimeout(timer);this.pending=undefined;}
 }
 private async metadata(command:string){const lines=await this.query(command,line=>line.startsWith('BODYMETA,'));return parseBodyMeta(lines.at(-1)!);}
 private async readLoop(){
  let buffer='';const decoder=new TextDecoder();
  while(true){const r=await this.reader!.read();if(r.done){if(!this.closing)throw Error('USB 连接断开');return;}buffer+=decoder.decode(r.value,{stream:true});let at;
   while((at=buffer.indexOf('\n'))>=0){const line=buffer.slice(0,at).replace(/\x1b\[[0-9;]*m/g,'').trim().replace(/^>\s*/,'');buffer=buffer.slice(at+1);
    if(this.identitySeen&&(line.includes('ESP-ROM:')||line.includes('rst:0x'))){this.owned=false;throw Error('设备重启：同步记录已中止');}
    if(!this.pending)continue;
    if(line.startsWith('BODYERROR')){this.pending.reject(Error(line));continue;}
    this.pending.lines.push(line);if(this.pending.lines.length>256)throw Error('USB 响应超过有界长度');
    if(this.pending.finish(line,this.pending.lines))this.pending.resolve(this.pending.lines.slice());
   }
   if(buffer.length>16384)throw Error('USB 行过长或缺少换行');
  }
 }
 async connect():Promise<BodyMeta>{
  const info=this.port.getInfo();if(info.usbVendorId!==0x303a||info.usbProductId!==0x1001)throw Error('请选择 ESP32 原生 USB 端口');
  try {
   await this.port.open({baudRate:115200,bufferSize:262144,flowControl:'none'});this.opened=true;
   await this.port.setSignals({dataTerminalReady:false,requestToSend:false});
   if(!this.port.readable||!this.port.writable)throw Error('USB 端口不可读写');
   this.reader=this.port.readable.getReader();this.writer=this.port.writable.getWriter();
   this.pump=this.readLoop().catch(e=>{this.failed=true;this.pending?.reject(e instanceof Error?e:Error(String(e)));if(!this.closing)this.stopped(String(e));});
   const status=await this.query('system_status',(_,lines)=>/Run requested:\s+(yes|no)/.test(lines.join('\n'))&&/Output allowed:\s+(yes|no)/.test(lines.join('\n')));
   if(!/Run requested:\s+no/.test(status.join('\n'))||!/Output allowed:\s+no/.test(status.join('\n')))throw Error('同步采集请在助力关闭时进行');
   const old=await this.metadata('body_record status');this.identitySeen=true;
   if(this.expectedBoot!==undefined&&old.bootId!==String(this.expectedBoot))throw Error('USB 与蓝牙启动身份不一致，请重新核对连接');
   if(old.enabled)throw Error('设备已有同步记录正在运行，请先结束原记录');
   const meta=await this.metadata('body_record start');if(this.failed)throw Error('USB 在启动记录期间中断');this.owned=true;
   if(meta.bootId!==old.bootId||meta.elfSha256!==old.elfSha256||!meta.enabled||meta.session!==old.session+1)throw Error('记录启动身份或会话异常');
   this.meta=meta;return meta;
  } catch(e){await this.disconnect();throw e;}
 }
 start(){if(!this.meta||this.loopTask)throw Error('同步采集尚未连接');this.loopTask=this.loop();}
 private async poll(){
  const lines=await this.query(`body_record ${this.meta!.session}:${this.cursor}`,line=>line.startsWith('BODYEND,'));
  const p=lines.at(-1)!.split(',');if(p.length!==7||p[1]!=='1'||!p.slice(2).every(x=>/^\d+$/.test(x)&&Number.isSafeInteger(Number(x))))throw Error('同步结束帧损坏');
  const [session,cursor,upper,emitted]=p.slice(2).map(Number);
  if(session!==this.meta!.session||cursor<this.cursor||upper<cursor)throw Error('同步会话或序号改变');
  const rows=lines.filter(l=>l.startsWith('BODY,'));if(rows.length!==emitted||emitted>24)throw Error('同步响应缺帧');
  let last=this.cursor;
  for(const raw of rows){const f=parseBodyFrame(raw,this.meta!);if(f.id<=last||f.id>upper)throw Error('同步响应序号异常');this.receive(f);last=f.id;}
  if(last!==cursor)throw Error('同步响应尾部缺帧');this.cursor=cursor;return cursor<upper;
 }
 private async loop(){try{while(!this.closing&&!this.failed){const backlog=await this.poll();if(!backlog)await new Promise(r=>setTimeout(r,30));}}catch(e){if(!this.closing)this.stopped(String(e));} }
 async disconnect():Promise<void>{
  if(this.closing)return;this.closing=true;await this.loopTask;
  let failure:unknown;
  try {if(this.owned&&!this.failed){const meta=await this.metadata('body_record stop');this.owned=false;
    if(this.meta&&(meta.bootId!==this.meta.bootId||meta.session!==this.meta.session))throw Error('停止时记录身份改变');
    if(this.meta)for(let i=0;i<3&&this.cursor<meta.latest;i++)await this.poll();
   }}catch(e){failure=e;}
  finally{this.pending?.reject(Error('同步采集已关闭'));await this.reader?.cancel().catch(()=>{});await this.pump;this.reader?.releaseLock();this.writer?.releaseLock();if(this.opened)await this.port.close();}
  if(failure)throw failure;
 }
}
