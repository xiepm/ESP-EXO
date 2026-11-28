import {decodeDiagnosticWords, DIAGNOSTIC_STAGE_NAMES} from './exo-assist-diagnostic.ts';
export const PHASE_TRACE_BASE=200, PHASE_TRACE_EVENT_WORDS=28, PHASE_TRACE_MAX=285;
export const ESTIMATOR_STATES=['UNAVAILABLE','ACQUIRING','LOCKED','DEGRADED','REACQUIRE'];
export const MOTION_STATES=['NO_DATA','STANDING','STARTING','MOVING','STOPPING'];
export const PHASE_GATE_REASONS=['未启动','急停','输入无效','估计无效','运动未就绪','等待新锚点'];
export const INPUT_REJECTIONS=['没有新反馈','输入源无效','A 观测拒绝','B 观测拒绝','事件拒绝','对侧支持拒绝'];
export const ESTIMATOR_REJECTIONS=['反馈源无效','几何观测拒绝','事件锚定拒绝','超出历史窗口','证据超时','时钟或序号异常','几何未标定为时间相位','事件离群待复核'];
export const EVENT_REJECTIONS=['周期过短','周期过长','局部反弹','相对摆幅不足'];
export const OBSERVATION_REJECTIONS=['输入无效','重复反馈','配置不符','反馈过期','坐标代次变化','速度未标定','速度不一致','相图半径异常','相位反向','事件与几何不一致','历史不足','无有效周期','反馈缺口','位置跳变','映射不支持','事件超时','电机反馈不可用','短时局部回退（降质）'];
export const PHASE_UPDATES=['预测','几何更新','事件锚定','初次定相','推进限速','重捕获复位','事件维持','等待下一周期事件','迟到事件仅更新频率','几何进度更新频率','新锚点相位收敛中','事件暂超时（保留历史、关闭有效性）','运动证据支持的相位纠偏'];
export type PhaseTracePacket={kind:'phaseTrace';schemaVersion:1;packetType:8;raw:Uint8Array<ArrayBuffer>;
 side:number;page:number;streamSequence:number;sampleSequence:number;words:number[]};
export type PhaseTraceWords=[number[]|null,number[]|null];
export function parsePhaseTrace(raw:Uint8Array<ArrayBuffer>):PhaseTracePacket {
 if(raw.length!==20||raw[0]!==1||raw[1]!==8||raw[2]>1||raw[3]>=57)throw new Error('相位追溯帧格式错误');
 const v=new DataView(raw.buffer,raw.byteOffset,raw.byteLength),streamSequence=v.getUint16(4,true),sampleSequence=v.getUint32(6,true);
 if(!streamSequence||!sampleSequence)throw new Error('相位追溯序号无效');
 return {kind:'phaseTrace',schemaVersion:1,packetType:8,raw,side:raw[2],page:raw[3],streamSequence,sampleSequence,
  words:Array.from({length:5},(_,i)=>v.getUint16(10+2*i,true))};
}
function readers(w:readonly number[]) {
 const u=(i:number)=>w[i]+w[i+1]*65536;
 const id=(i:number)=>(BigInt(u(i))+(BigInt(u(i+2))<<BigInt(32))).toString();
 const time=(i:number)=>{const t=Number(id(i));if(!Number.isSafeInteger(t))throw new Error('相位追溯时间超出精确范围');return t;};
 const f=(i:number)=>{const v=new DataView(new ArrayBuffer(4));v.setUint32(0,u(i),true);const n=v.getFloat32(0,true);return Number.isFinite(n)?n:null;};
 return {u,id,time,f};
}
export function validatePhaseTrace(w:unknown):asserts w is number[] {
 if(!Array.isArray(w)||w.length<140||w.length>285||w.length%5||w.some(x=>!Number.isInteger(x)||x<0||x>65535)||
    ![1,2,3].includes(w[0])||w[1]!==w.length||w[2]>(w[0]===3?1023:511)||w[3]>4||(w[0]===3&&w[3]>3)||w.length!==Math.ceil(((w[0]===3?200:w[0]===2?170:140)+w[3]*28)/5)*5||w[68]>4||w[69]>4)
  throw new Error('相位追溯数据无效');
 const {u,time,f}=readers(w),now=time(10);
 if(!(w[2]&1)||!u(4)||!u(6)||!now||!w[86]||w[88]>w[86]||w[89]>w[86])throw new Error('相位追溯控制帧无效');
 for(const n of [14,18,22,26,30])if(time(n)>now)throw new Error('追溯时间晚于控制帧');
 if((w[2]&16)&&!(w[2]&8))throw new Error('无效参考不能获得相位许可');
 for(const [flag,index] of [[2,40],[4,42],[8,44]]) {
  const p=f(index);if((w[2]&flag)&&(p===null||p<0||p>=1))throw new Error('相位有效位与值矛盾');
 }
 if((w[2]&8)&&(f(46)===null||(f(46)??0)<=0))throw new Error('有效相位缺少频率');
 if((w[2]&128)&&(f(90)===null||f(92)===null))throw new Error('相位变化分解无效');
 if((w[2]&64)&&u(121)!==u(4))throw new Error('力矩诊断与相位不是同一控制帧');
 if(w[0]>=2&&(w[164]>2||w[165]>7||w[166]>1||
    (w[166]&&[140,142,144,146,148,150,152,154,156].some(i=>f(i)===null))))
  throw new Error('几何追溯参数无效');
 if(w[0]===3) {
  if(w[170]>15||w[171]>3||((w[170]&2)&&!(w[170]&1)))throw new Error('动态状态标志无效');
  if(w[170]&1) {
   if(f(174)===null||f(174)!<0||f(176)===null||f(176)!<0||f(176)!>.5||f(190)===null||f(46)===null||f(46)!<=0)throw new Error('动态状态数值无效');
  }
  if((w[170]&2)&&f(172)===null)throw new Error('频率变化率无效');
 }
 for(let i=0;i<w[3];i++) {
  const b=(w[0]===3?200:w[0]===2?170:140)+i*28,te=time(b+4),tc=time(b+8);time(b+12);
  if((w[b+20]&15)<1||(w[b+20]&15)>2||!te||tc<te||tc>now||!u(b+24)||!u(b+26))throw new Error('事件时间或来源无效');
 }
}
export function validatePhaseTracePair(w:unknown):asserts w is PhaseTraceWords {
 if(!Array.isArray(w)||w.length!==2)throw new Error('左右相位追溯格式错误');
 for(const side of w)if(side!==null)validatePhaseTrace(side);
 if(w[0]&&w[1]&&[4,5,6,7,8,9,10,11,12,13,84,85,86].some(i=>w[0][i]!==w[1][i]))
  throw new Error('左右相位追溯不属于同一控制窗口');
}
export class PhaseTraceAssembler {
 private rows=new Map<string,{pages:(number[]|null)[];bad:boolean}>();
 reset(){this.rows.clear();}
 accept(p:PhaseTracePacket):{words:number[]|null;conflict:boolean}|null {
  const key=`${p.streamSequence}:${p.sampleSequence}:${p.side}`;
  let r=this.rows.get(key);if(!r){r={pages:Array(57).fill(null),bad:false};this.rows.set(key,r);}
  while(this.rows.size>16)this.rows.delete(this.rows.keys().next().value!);
  if(r.bad)return null;
  const old=r.pages[p.page];
  if(old&&old.some((v,i)=>v!==p.words[i])){r.bad=true;return {words:null,conflict:true};}
  r.pages[p.page]=p.words.slice();
  if(!r.pages[0])return null;
  const count=r.pages[0][1]/5;
  if(!Number.isInteger(count)||count<28||count>57||r.pages.slice(count).some(Boolean)) {
   r.bad=true;return {words:null,conflict:true};
  }
  if(r.pages.slice(0,count).some(x=>!x))return null;
  const words=r.pages.slice(0,count).flat() as number[];
  try{validatePhaseTrace(words);}catch{r.bad=true;return {words:null,conflict:true};}
  return {words,conflict:false};
 }
}
export function decodePhaseTrace(w:readonly number[]) {
 const {u,id,time,f}=readers(w);
 return {schema:w[0],flags:w[2],controlSequence:u(4),coordinateEpoch:u(6),permitEpoch:u(8),controlUs:time(10),sourceUs:time(14),
  timeObservedUs:time(18),geometryObservedUs:time(22),lastGeometryUs:time(26),anchorUs:time(30),anchorId:id(34),sourceCount:u(38),
  timePhase:f(40),geometryPhase:f(42),phase:f(44),frequencyHz:f(46),quality:f(48),timePeriodS:f(50),geometryPeriodS:f(52),geometryQuality:f(54),
  geometryInnovation:f(56),eventInnovation:f(58),inputRejection:u(60),estimatorRejection:u(62),observationRejection:u(64),inhibit:u(66),
  estimatorState:w[68],motionState:w[69],evidence:u(70),normalizationEventId:id(72),periodEventId:id(76),timeAnchorId:id(80),
  windowStartSequence:u(84),windowTicks:w[86],lostEvents:w[87],geometryUpdates:w[88],eventUpdates:w[89],
  deltaValid:Boolean(w[2]&128),predictionDelta:f(90),correctionDelta:f(92),updates:u(94),windowRejections:u(96),stateChanges:w[98],resets:w[99],
  diagnostic:w[2]&64?decodeDiagnosticWords(w.slice(100,140)):null,
  geometryDiagnostic:w[0]>=2?{available:Boolean(w[166]),x:f(140),y:f(142),radius:f(144),center:f(146),amplitude:f(148),velocityCenter:f(150),periodS:f(152),rawPhase:f(154),backwardCycle:f(156),backwardDurationUs:u(158),windowMaxBackwardCycle:f(160),windowMaxBackwardDurationUs:u(162),reversalState:w[164],windowReversalStates:w[165]}:null,
  dynamics:w[0]===3?{flags:w[170],mode:w[171],frequencyRateHzS:w[170]&2?f(172):null,frequencySpreadHz:w[170]&1?f(174):null,uncertaintyPercent:!(w[170]&1)||f(176)===null?null:f(176)!*100,
   predictionHorizonUs:u(178),eventResidualAgeUs:u(180),geometryResidualAgeUs:u(182),eventConfirmationDelayUs:u(184),
   eventResidualRms:w[170]&4?f(186):null,geometryResidualRms:w[170]&8?f(188):null,correctionDebt:w[170]&1?f(190):null}:null,
  events:Array.from({length:w[3]},(_,i)=>{const b=(w[0]===3?200:w[0]===2?170:140)+i*28;return {id:id(b),teUs:time(b+4),tcUs:time(b+8),cycleStartUs:time(b+12),
   periodS:f(b+16),excursionDeg:f(b+18),kind:w[b+20]&15,accepted:Boolean(w[b+20]&16),confirmed:Boolean(w[b+20]&32),
   timingResolutionUs:(w[b+20]>>>8)?(w[b+20]>>>8)*4000:null,
   timingResolutionSaturated:(w[b+20]>>>8)===255,completeCycle:Boolean(w[b+20]&64),calibrated:Boolean(w[b+20]&128),quality:w[b+21]===65535?null:w[b+21]/10000,
   rejection:u(b+22),controlSequence:u(b+24),coordinateEpoch:u(b+26)};})};
}
export function maskNames(mask:number,names:readonly string[]) {return names.filter((_,i)=>mask&(1<<i)).join('、')||'无';}
export const PHASE_TRACE_CSV_FIELDS=['phaseTraceExpected','phaseTraceConflictMask','phaseTraceWords',
 ...['left','right'].flatMap(s=>['ControlSequence','ControlUs','SourceUs','TimeObservedUs','GeometryObservedUs','Phase','FrequencyHz',
  'EstimatorState','MotionState','Inhibit','Updates','WindowTicks','PredictionDelta','CorrectionDelta','EventsLost','Events','InternalPhasePercent','FinalPhasePercent','AssistAllowed','GeometryDiagnostic','Dynamics',
  ...DIAGNOSTIC_STAGE_NAMES.map((_,i)=>`TorqueStage${i}Nm`)].map(f=>s+'Trace'+f))];
export function phaseTraceCsvValues(expected?:boolean,conflict?:number,w?:PhaseTraceWords):(string|number|boolean|null)[] {
 return [expected??false,conflict??0,w?JSON.stringify(w):'',...[0,1].flatMap(i=>{
  const words=w?.[i];if(!words)return Array(30).fill(null);
  const d=decodePhaseTrace(words);return [d.controlSequence,d.controlUs,d.sourceUs,d.timeObservedUs,d.geometryObservedUs,d.phase,d.frequencyHz,
   ESTIMATOR_STATES[d.estimatorState],MOTION_STATES[d.motionState],d.inhibit,d.updates,d.windowTicks,
   d.deltaValid?d.predictionDelta:null,d.deltaValid?d.correctionDelta:null,d.lostEvents,JSON.stringify(d.events),
   d.phase===null?null:d.phase*100,(d.flags&8)&&d.phase!==null?d.phase*100:null,Boolean(d.flags&16),d.geometryDiagnostic?JSON.stringify(d.geometryDiagnostic):null,d.dynamics?JSON.stringify(d.dynamics):null,
   ...(d.diagnostic?.stages??Array(9).fill(null))];
 })];
}
