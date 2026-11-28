/** Batch-4 wire: a complete causal control-frame snapshot, never joined by host arrival time. */
import {quaternionToEuler,attitudeAxisValue} from './exo-attitude.ts';
export type BodyMeta={bootId:string;firmware:string;elfSha256:string;session:number;enabled:boolean;oldest:number;latest:number;overwritten:number;raw:string};
export type BodyFrame={meta:BodyMeta;id:number;sequence:number;epoch:number;us:string;flags:number;words:number[];hex:string;raw:string};
export type BodyBundle={schema:'exo-body-v1';meta:BodyMeta;frames:BodyFrame[];issues:string[]};
export const BODY_LIMIT=30000;
function uint(s:string){if(!/^\d+$/.test(s)||Number(s)>0xffffffff)throw Error('同步记录整数无效');return Number(s);}
export function bodyCrc(bytes:Uint8Array){let crc=0xffffffff;for(const b of bytes){crc^=b;for(let i=0;i<8;i++)crc=(crc>>>1)^((crc&1)?0xedb88320:0);}return (crc^0xffffffff)>>>0;}
export function bodyUs(w:number[],i:number):string{return (BigInt(w[i])+ (BigInt(w[i+1])<<BigInt(32))).toString();}
const scratch=new DataView(new ArrayBuffer(4));
export function bodyFloat(f:BodyFrame,i:number):number|null{scratch.setUint32(0,f.words[i],true);const n=scratch.getFloat32(0,true);return Number.isFinite(n)?n:null;}
export function parseBodyMeta(raw:string):BodyMeta {
 const p=raw.trim().split(',');if(p.length!==12||p[0]!=='BODYMETA'||p[1]!=='1'||p[6]!=='192'||p[7]!=='32'||!/^\d+\.\d+\.\d+$/.test(p[3])||! /^[a-f0-9]{64}$/.test(p[4]))throw Error('不支持或损坏的 IMU 同步协议身份');
 uint(p[2]);if(!['0','1'].includes(p[8]))throw Error('记录状态无效');
 return {bootId:p[2],firmware:p[3],elfSha256:p[4],session:uint(p[5]),enabled:p[8]==='1',oldest:uint(p[9]),latest:uint(p[10]),overwritten:uint(p[11]),raw:raw.trim()};
}
export function parseBodyFrame(raw:string,meta:BodyMeta):BodyFrame {
 const p=raw.trim().split(',');if(p.length!==6||p[0]!=='BODY'||p[1]!=='1'||! /^[a-f0-9]{1536}$/i.test(p[4])||! /^[a-f0-9]{8}$/i.test(p[5]))throw Error('IMU 同步帧长度或格式无效');
 const bytes=Uint8Array.from(p[4].match(/../g)!,x=>parseInt(x,16));if(bodyCrc(bytes)!==parseInt(p[5],16))throw Error('IMU 同步帧 CRC 错误');
 const v=new DataView(bytes.buffer),words=Array.from({length:192},(_,i)=>v.getUint32(i*4,true));
 if(words[0]!==1||words[1]!==uint(p[2])||words[1]!==meta.session||words[2]!==uint(p[3])||!words[2])throw Error('IMU 同步帧身份不匹配');
 return {meta,id:words[2],sequence:words[3],epoch:words[4],us:bodyUs(words,5),flags:words[9],words,hex:p[4].toLowerCase(),raw:raw.trim()};
}
export function appendBodyFrame(bundle:BodyBundle,frame:BodyFrame):boolean {
 const prev=bundle.frames.at(-1);
 if(frame.meta.bootId!==bundle.meta.bootId||frame.meta.session!==bundle.meta.session||frame.meta.elfSha256!==bundle.meta.elfSha256)throw Error('设备或记录会话改变');
 if(prev&&frame.id<=prev.id){const old=bundle.frames.find(f=>f.id===frame.id);if(old?.hex===frame.hex)return false;throw Error('同步记录序号回退或重复帧冲突');}
 if(prev&&BigInt(frame.us)<=BigInt(prev.us))throw Error('主控时钟回退');
 if(bundle.frames.length>=BODY_LIMIT)throw Error('本段已达 30000 帧，请保存后开始新段');
 const expected=prev?prev.id+1:1;if(frame.id!==expected)bundle.issues.push(`缺失记录 ${expected}–${frame.id-1}`);
 bundle.frames.push(frame);return true;
}
export function bodyJsonl(bundle:BodyBundle):string {
 return [JSON.stringify({type:'body_meta',raw:bundle.meta.raw}),...bundle.frames.map(f=>JSON.stringify({type:'body_frame',raw:f.raw})),JSON.stringify({type:'body_issues',issues:bundle.issues})].join('\n')+'\n';
}
export function parseBodyFile(text:string):BodyBundle {
 if(text.length>64*1024*1024)throw Error('同步文件超过 64 MB');
 if(text.startsWith('boot_id,')) {
  const rows=text.trim().split(/\r?\n/).map(line=>{const cells:string[]=[];let cell='',quoted=false;
   for(let i=0;i<line.length;i++){const c=line[i];if(c==='"'){if(quoted&&line[i+1]==='"'){cell+='"';i++;}else quoted=!quoted;}else if(c===','&&!quoted){cells.push(cell);cell='';}else cell+=c;}
   if(quoted)throw Error('CSV 引号未闭合');cells.push(cell);return cells;});
  const header=rows.shift()!;if(new Set(header).size!==header.length)throw Error('CSV 重复列');
  const at=(name:string)=>{const i=header.indexOf(name);if(i<0)throw Error('CSV 缺少 '+name);return i;};
  const mi=at('metadata_raw'),hi=at('wire_hex'),ci=at('crc32'),ii=at('record_id');
  const lines:string[]=[];for(const row of rows){if(row.length!==header.length)throw Error('CSV 列数无效');const meta=parseBodyMeta(row[mi]);lines.push(meta.raw,`BODY,1,${meta.session},${row[ii]},${row[hi]},${row[ci]}`);}
  return parseBodyFile(lines.join('\n'));
 }
 let bundle:BodyBundle|undefined;
 for(const line of text.split(/\r?\n/)) {
  if(!line.trim())continue;let raw=line;
  if(line.startsWith('{')){const row=JSON.parse(line);if(row.type==='body_issues'){if(bundle&&Array.isArray(row.issues))bundle.issues.push(...row.issues.filter((x:unknown)=>typeof x==='string'&&!bundle!.issues.includes(x)));continue;}if(typeof row.raw!=='string')throw Error('请选择网页同步 JSONL 或原始 USB raw.log');raw=row.raw;}
  raw=raw.replace(/\x1b\[[0-9;]*m/g,'').trim().replace(/^>\s*/,'');
  if(raw.startsWith('BODYMETA,')){const meta=parseBodyMeta(raw);if(bundle?.frames.length&&(meta.bootId!==bundle.meta.bootId||meta.session!==bundle.meta.session||meta.elfSha256!==bundle.meta.elfSha256))throw Error('文件含多个启动或记录会话，请分段导入');if(!bundle?.frames.length)bundle={schema:'exo-body-v1',meta,frames:[],issues:[]};}
  else if(raw.startsWith('BODY,')){if(!bundle)throw Error('记录缺少设备身份');appendBodyFrame(bundle,parseBodyFrame(raw,bundle.meta));}
  else if(raw.includes('ESP-ROM:')||raw.includes('rst:0x')){if(bundle?.frames.length)throw Error('记录中出现设备重启，请分段导入');bundle=undefined;}
  else if(raw.startsWith('BODYERROR')){if(bundle)bundle.issues.push(raw);}
 }
 if(!bundle?.frames.length)throw Error('文件没有有效同步帧');return bundle;
}
export type BodyChannel={key:string;title:string;unit:string;indices:number[];labels:string[];flag:number;source:'qmi'|'mag'|'hip'|'phase'|'afo'|'attitude';phase?:boolean;range:[number,number]};
export const BODY_CHANNELS:BodyChannel[]=[
 {key:'accel',title:'IMU 加速度',unit:'g',indices:[36,37,38],labels:['X','Y','Z'],flag:1,source:'qmi',range:[-2,2]},
 {key:'gyro',title:'IMU 角速度',unit:'°/s',indices:[39,40,41],labels:['X','Y','Z'],flag:1,source:'qmi',range:[-180,180]},
 {key:'mag',title:'IMU 磁场',unit:'μT',indices:[42,43,44],labels:['X','Y','Z'],flag:2,source:'mag',range:[-100,100]},
 {key:'attitude',title:'IMU 姿态角',unit:'°',indices:[],labels:['X 横滚','Y 俯仰','Z 航向'],flag:4,source:'attitude',range:[-180,180]},
 {key:'hip',title:'髋角度',unit:'°',indices:[102,150],labels:['左','右'],flag:0,source:'hip',range:[-45,60]},
 {key:'velocity',title:'髋角速度',unit:'°/s',indices:[103,151],labels:['左','右'],flag:0,source:'hip',range:[-180,180]},
 ...['A 时间相位','B 几何相位','内部估计相位','最终有效参考','AFO 参考相位（辅助）'].map((title,i):BodyChannel=>({key:`phase${i}`,title,unit:'%',indices:[96+(i===4?31:18+i),144+(i===4?31:18+i)],labels:['左','右'],flag:i===4?32:16,source:i===4?'afo':'phase',phase:true,range:[0,100]})),
];
export function bodyValue(f:BodyFrame,c:BodyChannel,axis:number):number|null {
 if(c.flag&&!(f.flags&c.flag))return null;const base=axis?144:96;
 if(c.source==='attitude'){
  if((f.words[28]&3)!==3||(f.words[28]&64))return null;
  const q=[45,46,47,48].map(i=>bodyFloat(f,i));
  const angles=q.every((v):v is number=>v!==null)?quaternionToEuler(q):null;
  return angles?attitudeAxisValue(angles,axis):null;
 }
 if(c.source==='hip'&&(!(f.words[base+5]&1)||(f.words[base+5]&4)))return null;
 if(c.key==='phase2'&&!(f.words[base+24]&1)||c.key==='phase3'&&!(f.words[base+24]&2)||c.source==='afo'&&!(f.words[base+34]&2))return null;
 const v=bodyFloat(f,c.indices[axis]);return v===null?null:c.phase?(v>=0&&v<1?v*100:null):v;
}
function source(f:BodyFrame,c:BodyChannel,axis:number):[string,string] {
 const w=f.words,b=axis?144:96;
 if(c.source==='attitude')return [bodyUs(w,29),`${w[25]}:${w[27]}:${w[28]&32}:${w[26]}`];
 if(c.source==='qmi')return [bodyUs(w,11),`${w[16]}:${w[25]}:${w[15]}`];
 if(c.source==='mag')return [bodyUs(w,18),`${w[23]}:${w[25]}:${w[22]}`];
 if(c.source==='hip')return [bodyUs(w,b),`${w[b+3]}:${w[b+2]}`];
 if(c.source==='afo')return [bodyUs(w,b+38),`${w[b+36]}:${w[b+45]}:${w[b+42]}:${w[b+43]}:${w[b+46]}:${w[b+44]}`];
 return [f.us,`${f.epoch}:${f.sequence}`];
}
export function bodyPaths(frames:BodyFrame[],c:BodyChannel,axis:number,endUs:string,seconds:number,range:[number,number]):string[] {
 const paths:string[]=[];let path='',previous:BodyFrame|undefined,previousTime='',identity='',lastValue=0;
 const flush=()=>{if(path)paths.push(path);path='';};
 for(const f of frames){const v=bodyValue(f,c,axis),[t,id]=source(f,c,axis);const x=Number(BigInt(t)-BigInt(endUs))/1e6;
  if(v===null||t==='0'||x>0){flush();previous=undefined;continue;}
  if(x < -seconds){previous=undefined;continue;}
  const contiguous=previous&&f.id===previous.id+1&&f.epoch===previous.epoch&&Number(BigInt(f.us)-BigInt(previous.us))<=50000;
  if(previous&&t===previousTime&&id===identity&&contiguous){previous=f;continue;}
  const dt=previous?Number(BigInt(t)-BigInt(previousTime)):0;
  const generation=id.substring(0,id.lastIndexOf(':')),oldGeneration=identity.substring(0,identity.lastIndexOf(':'));
  if(!contiguous||dt<=0||dt>50000||generation!==oldGeneration||(c.phase&&Math.abs(v-lastValue)>50)||(c.source==='attitude'&&Math.abs(v-lastValue)>180))flush();
  const px=48+(x+seconds)/seconds*584,py=190-(v-range[0])/(range[1]-range[0])*170;
  path+=`${path?'L':'M'}${px.toFixed(2)},${py.toFixed(2)}`;previous=f;previousTime=t;identity=id;lastValue=v;
 }flush();return paths;
}
export function bodyCsv(bundle:BodyBundle):string {
 const columns=BODY_CHANNELS.flatMap(c=>c.labels.map(l=>`${c.key}_${l}_${c.unit}`));
 const cell=(s:unknown)=>s==null?'':`"${String(s).replaceAll('"','""')}"`;
 return [['boot_id','session','record_id','control_us','flags','qmi_source_us','mag_source_us',...columns,'wire_hex','crc32','metadata_raw'].join(','),...bundle.frames.map(f=>[f.meta.bootId,f.meta.session,f.id,f.us,f.flags,bodyUs(f.words,11),bodyUs(f.words,18),...BODY_CHANNELS.flatMap(c=>c.labels.map((_,i)=>bodyValue(f,c,i))),f.hex,f.raw.split(',').at(-1),f.meta.raw].map(cell).join(','))].join('\r\n');
}
