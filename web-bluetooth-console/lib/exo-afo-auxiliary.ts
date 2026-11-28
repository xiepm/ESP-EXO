/** Independent diagnostic reference. No main-estimator or permit fallback. */
export const AFO_AUX_WORDS=120, AFO_AUX_PAGES=24;
export const AFO_STATES=['无数据','获取中','跟踪中','失效','停止'];
export const AFO_ORIGINS=['未映射','余弦振荡原点','同侧屈髋峰事件'];
export const AFO_MAPPING=['尚未映射','首次事件对齐','事件刷新','缺少事件时刻历史','映射过期'];
export const AFO_REASONS=['输入故障','数据过期','样本身份冲突','时间间隔异常','坐标代次变化','数值异常','没有运动','重建拟合不足'];
export type AfoAuxPair=[number[]|null,number[]|null];
export type AfoAuxPacket={kind:'afoAuxiliary';schemaVersion:1;packetType:12;raw:Uint8Array<ArrayBuffer>;side:number;page:number;streamSequence:number;sampleSequence:number;words:number[]};
export function parseAfoAux(raw:Uint8Array<ArrayBuffer>):AfoAuxPacket {
 if(raw.length!==20||raw[0]!==1||raw[1]!==12||raw[2]>1||raw[3]>=24)throw new Error('AFO 分包格式错误');
 const v=new DataView(raw.buffer,raw.byteOffset,raw.byteLength),streamSequence=v.getUint16(4,true),sampleSequence=v.getUint32(6,true);
 if(!streamSequence||!sampleSequence)throw new Error('AFO 分包序号错误');
 return {kind:'afoAuxiliary',schemaVersion:1,packetType:12,raw,side:raw[2],page:raw[3],streamSequence,sampleSequence,words:Array.from({length:5},(_,i)=>v.getUint16(10+2*i,true))};
}
export function decodeAfoAux(w:readonly number[]) {
 const u=(i:number)=>w[i]+w[i+1]*65536;
 const id=(i:number)=>(BigInt(u(i))+(BigInt(u(i+2))<<BigInt(32))).toString();
 const time=(i:number)=>{const n=Number(id(i));if(!Number.isSafeInteger(n))throw new Error('AFO 时间超出精确范围');return n;};
 const f=(i:number)=>{const v=new DataView(new ArrayBuffer(4));v.setUint32(0,u(i),true);const n=v.getFloat32(0,true);return Number.isFinite(n)?n:null;};
 return {flags:w[2],state:w[3],controlSequence:u(4),coordinateEpoch:u(6),outputUs:time(8),sourceEpoch:u(12),positionEpoch:u(14),sourceCount:u(16),sourceAgeUs:u(18),sourceUs:time(20),sampleUs:time(24),generation:u(28),reasons:u(30),resetReason:u(32),initializedUs:time(34),oscillatorOrigin:w[38],referenceOrigin:w[39],mappingReason:w[40],eventId:id(42),eventUs:time(46),confirmationUs:time(50),eventEpoch:u(54),evidenceMask:u(56),residualStartUs:time(58),residualEndUs:time(62),dtS:f(66),frequencyHz:f(68),frequencyRateHzS:f(70),oscillatorPhase:f(72),referencePhase:f(74),offsetCycle:f(76),reconstructedDeg:f(78),residualDeg:f(80),residualRmsDeg:f(82),residualTauS:f(84),residualSupportS:f(86),amplitudeDeg:f(88),cosineDeg:[90,92,94,96].map(f),sineDeg:[98,100,102,104].map(f),executionUs:u(106),maximumExecutionUs:u(108),clockId:w[110],windowFlags:w[111],windowTicks:w[112],invalidTicks:w[113],windowStartSequence:u(114),newSamples:w[116],mappingUpdates:w[117]};
}
export function validateAfoAux(w:unknown):asserts w is number[] {
 if(!Array.isArray(w)||w.length!==120||w.some(n=>!Number.isInteger(n)||n<0||n>65535)||w[0]!==1||w[1]!==120||w[2]>16383||w[3]>4||w[38]>2||w[39]>2||w[40]>4||w[41]||w[110]!==1||w[111]>31||!w[112]||w[113]>w[112]||w[116]>w[112]||w[117]>w[112]||w[118]||w[119])throw new Error('AFO 状态格式错误');
 const d=decodeAfoAux(w),has=(n:number)=>Boolean(d.flags&n),phase=(n:number|null)=>n!==null&&n>=0&&n<1;
 if(!d.controlSequence||!d.coordinateEpoch||!d.outputUs)throw new Error('AFO 控制帧身份错误');
 if(has(16)&&(!has(1)||!has(2)||!has(4)||!has(8)||d.state!==2))throw new Error('AFO 有效标志矛盾');
 if(has(8)&&(!phase(d.oscillatorPhase)||!d.sampleUs||d.sampleUs>d.outputUs||d.frequencyHz===null||d.frequencyHz<=0))throw new Error('AFO 振荡状态错误');
 if(has(32)&&(!has(16)||!phase(d.referencePhase)||d.referenceOrigin!==2||d.eventId==='0'||d.eventUs>d.confirmationUs||d.confirmationUs>d.outputUs||d.eventEpoch!==d.coordinateEpoch))throw new Error('AFO 事件映射错误');
 if(has(128)&&(!has(64)||has(256)||d.dtS===null||d.dtS<.000999||d.dtS>.050001||d.frequencyRateHzS===null))throw new Error('AFO 变化率时间基准错误');
 if(d.residualStartUs>d.residualEndUs||d.residualEndUs>d.outputUs)throw new Error('AFO 残差窗口错误');
}
export function validateAfoAuxPair(w:unknown):asserts w is AfoAuxPair {
 if(!Array.isArray(w)||w.length!==2)throw new Error('AFO 左右状态格式错误');
 for(const side of w)if(side!==null)validateAfoAux(side);
 if(w[0]&&w[1]&&[4,5,6,7,8,9,10,11,110,112,114,115].some(i=>w[0][i]!==w[1][i]))throw new Error('AFO 左右控制窗口不一致');
}
/** Bounded, conflict tombstones survive retransmission for the retained window. */
export class AfoAuxAssembler {
 private rows=new Map<string,{pages:(number[]|null)[];bad:boolean}>();
 reset(){this.rows.clear();}
 accept(p:AfoAuxPacket):{words:number[]|null;conflict:boolean}|null {
  const key=`${p.streamSequence}:${p.sampleSequence}:${p.side}`;
  let row=this.rows.get(key);if(!row){row={pages:Array(24).fill(null),bad:false};this.rows.set(key,row);}
  while(this.rows.size>16)this.rows.delete(this.rows.keys().next().value!);
  if(row.bad)return null;
  const old=row.pages[p.page];
  if(old&&old.some((n,i)=>n!==p.words[i])){row.bad=true;return {words:null,conflict:true};}
  row.pages[p.page]=p.words.slice();if(row.pages.some(p=>!p))return null;
  const words=row.pages.flat() as number[];
  try{validateAfoAux(words);}catch{row.bad=true;return {words:null,conflict:true};}
  return {words,conflict:false};
 }
}
/** Bind detail to the sampled control frame; never borrow a nearby frame. */
export function validateAfoAuxFrame(pair:AfoAuxPair,timestampMs:number,trace?:[number[]|null,number[]|null]) {
 validateAfoAuxPair(pair);
 for(let i=0;i<2;i++)if(pair[i]) {
  const d=decodeAfoAux(pair[i]!);
  if((Math.floor(d.outputUs/1000)>>>0)!==timestampMs)throw new Error('AFO 输出时间与采样帧不一致');
  const w=trace?.[i];
  if(w&&(w[4]+w[5]*65536!==d.controlSequence||w[6]+w[7]*65536!==d.coordinateEpoch||[0,1,2,3].some(k=>w[10+k]!==pair[i]![8+k])))throw new Error('AFO 与主追溯控制帧不一致');
 }
}
