/** Schema 1 type 4: 23 pages, frozen health snapshot, tied to type 5 waveform. */
export const HEALTH_STAGES=['读取反馈','传感快照','步态估计','自适应助力','外层助力处理','输出门与CAN提交','诊断与遥测','其余与发布'] as const;
export const FAULT_DETAILS=['控制间隔超过允许上限（30ms）','输入有效性检查失败','角度/速度非有限数','绝对角度/速度异常','源时间倒退或在未来','新反馈间隔超过50ms','角度跳变超过速度推算界限','坐标代次变化','系统紧急状态','观察器积分失败','曲线或限幅计算失败','既有配置锁存或未细分锁存','关节无效','电机离线','电机故障','反馈年龄超过50ms','反馈时间倒退','反馈计数倒退','双侧反馈时差超过20ms','采集时间无效或反馈来自未来','控制序号未递增','控制时间戳非正','控制时间倒退或间隔无效'] as const;
export type ControlHealthPacket={kind:'controlHealth';schemaVersion:1;packetType:4;raw:Uint8Array<ArrayBuffer>;page:number;streamSequence:number;sampleSequence:number;words:number[]};
export function parseControlHealth(raw:Uint8Array<ArrayBuffer>):ControlHealthPacket {
 if(raw.length!==20||raw[0]!==1||raw[1]!==4||raw[2]>=23||raw[3]!==23)throw new Error('控制诊断帧格式错误');
 const v=new DataView(raw.buffer,raw.byteOffset,raw.byteLength),streamSequence=v.getUint16(4,true),sampleSequence=v.getUint32(6,true);
 if(!streamSequence||!sampleSequence)throw new Error('控制诊断序号无效');
 return {kind:'controlHealth',schemaVersion:1,packetType:4,raw,page:raw[2],streamSequence,sampleSequence,words:Array.from({length:5},(_,i)=>v.getUint16(10+i*2,true))};
}
export function validateHealthWords(w:unknown):asserts w is number[] {
 if(!Array.isArray(w)||w.length!==115||w.some(x=>!Number.isInteger(x)||x<0||x>65535)||w[0]!==1||w[1]!==8)throw new Error('控制诊断数据无效');
}
export class ControlHealthAssembler {
 private rows=new Map<string,{pages:(number[]|null)[];bad:boolean}>();
 reset(){this.rows.clear();}
 accept(p:ControlHealthPacket):number[]|null {
  const key=`${p.streamSequence}:${p.sampleSequence}`;let r=this.rows.get(key);
  if(!r){r={pages:Array(23).fill(null),bad:false};this.rows.set(key,r);}
  while(this.rows.size>8)this.rows.delete(this.rows.keys().next().value!);
  if(r.bad)return null;const old=r.pages[p.page];
  if(old&&old.some((x,i)=>x!==p.words[i])){r.bad=true;throw new Error('控制诊断页冲突');}
  r.pages[p.page]=p.words.slice();if(r.pages.some(x=>x===null))return null;
  const w=r.pages.flat() as number[];try{validateHealthWords(w);}catch(e){r.bad=true;throw e;}return w;
 }
}
export function decodeHealth(w:readonly number[]) {
 const u=(i:number)=>w[i]+w[i+1]*65536;
 const f=(i:number)=>{const b=new ArrayBuffer(4),v=new DataView(b);v.setUint32(0,u(i),true);const n=v.getFloat32(0,true);return Number.isFinite(n)?n:null;};
 const fault=(base:number)=>({present:Boolean(w[base+31]&1),postPresent:Boolean(w[base+31]&2),postValid:Boolean(w[base+31]&4),previousPresent:Boolean(w[base+31]&8),inputValid:Boolean(w[base+31]&16),epoch:u(base),sequence:u(base+2),timeMs:u(base+4),detail:u(base+6),dtUs:u(base+8),feedbackIntervalUs:u(base+10),ageUs:u(base+12),skewUs:u(base+14),previousAngle:f(base+16),previousSpeed:f(base+18),angle:f(base+20),speed:f(base+22),postAngle:f(base+24),postSpeed:f(base+26),postDtUs:u(base+28),faults:w[base+30]});
 const count=u(4),periodSum=u(6);
 return {sequence:u(2),count,periodSum,frequencyHz:periodSum&&periodSum!==4294967295?u(48)*1e6/periodSum:null,lastPeriodUs:u(8),maxPeriodUs:u(10),lastExecutionUs:u(12),maxExecutionUs:u(14),meanExecutionUs:u(16),misses:u(18),skips:u(20),totalMisses:u(22),totalSkips:u(24),stageMax:w.slice(26,34),stageLast:w.slice(34,42),wakeUs:u(42),maxWakeUs:u(44),budgetUs:u(46),periodCount:u(48),faults:[fault(50),fault(82)]};
}
export const HEALTH_FAULT_FIELDS=['Present','Epoch','Sequence','TimeMs','Subtype','ControlIntervalUs','FeedbackIntervalUs','FeedbackAgeUs','PairSkewUs','PreviousPresent','PreviousAngleDeg','PreviousSpeedDegS','AngleDeg','SpeedDegS','PostPresent','PostInputValid','PostAngleDeg','PostSpeedDegS','PostIntervalUs','Faults','InputValid'];
export const HEALTH_CSV_FIELDS=['healthExpected','controlHealthWords','controlWindowHz','controlMeanExecutionUs','controlMaxExecutionUs','controlMaxPeriodUs','controlDeadlineMisses','controlSkippedCycles',...HEALTH_STAGES.map((_,i)=>`controlStage${i}MaxUs`),...['left','right'].flatMap(side=>HEALTH_FAULT_FIELDS.map(f=>side+'FirstFault'+f))];
export function healthCsvValues(expected?:boolean,w?:number[]):(string|number|boolean|null)[] {
 if(!w)return [expected??false,'',...Array(HEALTH_CSV_FIELDS.length-2).fill(null)];const h=decodeHealth(w);
 return [expected??true,JSON.stringify(w),h.frequencyHz,h.meanExecutionUs,h.maxExecutionUs,h.maxPeriodUs,h.misses,h.skips,...h.stageMax,...h.faults.flatMap(f=>!f.present?[false,...Array(HEALTH_FAULT_FIELDS.length-1).fill(null)]:[f.present,f.epoch,f.sequence,f.timeMs,f.detail,f.dtUs,f.feedbackIntervalUs,f.ageUs,f.skewUs,f.previousPresent,f.previousPresent?f.previousAngle:null,f.previousPresent?f.previousSpeed:null,f.angle,f.speed,f.postPresent,f.postPresent?f.postValid:null,f.postPresent?f.postAngle:null,f.postPresent?f.postSpeed:null,f.postPresent?f.postDtUs:null,f.faults,f.inputValid])];
}
