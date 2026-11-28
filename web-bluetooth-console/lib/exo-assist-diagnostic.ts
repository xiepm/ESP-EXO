/** 0.11.31 sampled control snapshots + counters of every executed control tick.
 * Never join by arrival time or substitute an old diagnostic for a missing one. */
export type AssistDiagnosticPacket={kind:'assistDiagnostic';schemaVersion:number;packetType:number;
  raw:Uint8Array<ArrayBuffer>;side:number;page:number;streamSequence:number;sampleSequence:number;words:number[]};
export const ZERO_REASONS=['非零助力','等级或上限为零','未启动 / 停止','输入无效 / 时间异常',
  '范围 / 锁存 / 配置故障','相位 / 事件未就绪','启动增益为零','相位增益为零','幅度增益为零',
  '速度增益为零','运动方向不符','配置曲线接近零','安全限幅至零','建议未接纳 / 影子模式',
  '输出门 / 发送未确认','多重缩放 / 低于分辨率 / 未知'] as const;
export const supportsAssistDiagnostic=(info?:{firmware:readonly number[]}|null)=>['0.11.31','0.11.32','0.11.33','0.11.34','0.11.35','0.11.36','0.11.37', '0.11.38', '0.11.39', '0.11.40', '0.11.41', '0.11.42', '0.11.43', '0.11.44', '0.11.45', '0.11.46', '0.11.47', '0.11.48'].includes(info?.firmware.join('.')??'');
export function parseAssistDiagnostic(raw:Uint8Array<ArrayBuffer>):AssistDiagnosticPacket {
  if(raw.length!==20||raw[0]!==1||raw[1]!==2||raw[2]>1||raw[3]>7)throw new Error('助力诊断帧格式错误');
  const v=new DataView(raw.buffer,raw.byteOffset,raw.byteLength),streamSequence=v.getUint16(4,true),sampleSequence=v.getUint32(6,true);
  if(!streamSequence||!sampleSequence)throw new Error('助力诊断序号无效');
  return {kind:'assistDiagnostic',schemaVersion:1,packetType:2,raw,side:raw[2],page:raw[3],streamSequence,sampleSequence,
    words:Array.from({length:5},(_,i)=>v.getUint16(10+2*i,true))};
}
export class AssistDiagnosticAssembler {
  private rows=new Map<string,{pages:(number[]|null)[];bad:boolean}>();
  reset(){this.rows.clear();}
  accept(p:AssistDiagnosticPacket):number[][]|null {
    const key=`${p.streamSequence}:${p.sampleSequence}`;
    let r=this.rows.get(key);if(!r){r={pages:Array(16).fill(null),bad:false};this.rows.set(key,r);}
    while(this.rows.size>8)this.rows.delete(this.rows.keys().next().value!);
    if(r.bad)return null;
    const index=p.side*8+p.page,old=r.pages[index];
    if(old&&old.some((x,i)=>x!==p.words[i])){r.bad=true;throw new Error('同一采样的诊断页冲突');}
    r.pages[index]=p.words.slice();
    if(r.pages.some(x=>x===null))return null;
    const words=[r.pages.slice(0,8).flat() as number[],r.pages.slice(8).flat() as number[]];
    try{validateDiagnosticWords(words);}catch(e){r.bad=true;throw e;}
    return words;
  }
}
export function validateDiagnosticWords(value:unknown):asserts value is number[][] {
  if(!Array.isArray(value)||value.length!==2||value.some(a=>!Array.isArray(a)||a.length!==40||a.some(v=>!Number.isInteger(v)||v<0||v>65535)))throw new Error('诊断数据长度或数值无效');
  const [l,r]=value as number[][];
  if([21,22,23,24,34,35].some(i=>l[i]!==r[i]))throw new Error('左右诊断不属于同一控制快照');
  for(const w of [l,r]) {
    if((w[8]&255)>100||(w[8]>>>8)>4||(w[39]>>>8)>15)throw new Error('诊断状态无效');
    for(const n of [5,6,7])for(const x of [w[n]&255,w[n]>>>8])if(x>200&&x!==255)throw new Error('诊断增益无效');
    const count=w.slice(26,34).flatMap(x=>[x&255,x>>>8]);
    if(!(w[0]&2048)&&count.reduce((a,b)=>a+b,0)!==w[23])throw new Error('诊断周期计数不守恒');
  }
}
export function decodeDiagnosticWords(w:readonly number[]) {
  const gain=(v:number)=>v===255?null:v/200;
  const torque=(v:number)=>v===32768?null:(v>32767?v-65536:v)/1000;
  const u=(v:number,scale=1)=>v===65535?null:v/scale;
  return {flags:w[0],reasons:w[1],sourceAgeMs:u(w[2]),faults:w[3],lockReasons:w[4],
    predictionGain:gain(w[5]&255),waitingGain:gain(w[5]>>>8),startupGain:gain(w[6]&255),phaseGain:gain(w[6]>>>8),
    amplitudeGain:gain(w[7]&255),speedGain:gain(w[7]>>>8),levelPercent:w[8]&255,motionState:w[8]>>>8,
    stages:w.slice(9,18).map(torque),periodMs:u(w[18]),eventAgeMs:u(w[19]),predictionError:u(w[20],10000),
    controlSequence:w[21]+w[22]*65536,windowTicks:w[23],windowMs:u(w[24]),windowReasons:w[25],
    counts:w.slice(26,34).flatMap(x=>[x&255,x>>>8]),generation:w[34]+w[35]*65536,
    referenceAmplitude:u(w[36],100),amplitude:u(w[37],100),speed:u(w[38],100),rejectReason:w[39]&255,primary:w[39]>>>8,
    applicable:Boolean(w[0]&1024),saturated:Boolean(w[0]&2048)};
}
export const DIAGNOSTIC_STAGE_NAMES=['配置曲线','启动渐入后','相位增益后','运动增益后','方向检查后',
  '安全限幅后','外层上限与单侧等级后建议','确认发送的助力增量','最终前馈命令'] as const;
export const DIAGNOSTIC_CSV_FIELDS=['Flags','Reasons','SourceAgeMs','Faults','LockReasons','PredictionGain','WaitingGain',
  'StartupGain','PhaseGain','AmplitudeGain','SpeedGain','LevelPercent','MotionState','RawNm','StartupNm','QualityNm',
  'MotionNm','DirectionNm','LimitedNm','SuggestionNm','AppliedNm','FinalNm','PeriodMs','EventAgeMs','PredictionError',
  'ControlSequence','WindowTicks','WindowMs','WindowReasons',...ZERO_REASONS.map((_,i)=>`Reason${i}Ticks`),
  'Generation','ReferenceAmplitudeDeg','AmplitudeDeg','SpeedDegS','RejectReason','PrimaryReason'];
export function diagnosticCsvValues(w?:readonly number[]):(number|null)[] {
  if(!w)return DIAGNOSTIC_CSV_FIELDS.map(()=>null);
  const d=decodeDiagnosticWords(w);return [d.flags,d.reasons,d.sourceAgeMs,d.faults,d.lockReasons,d.predictionGain,d.waitingGain,
    d.startupGain,d.phaseGain,d.amplitudeGain,d.speedGain,d.levelPercent,d.motionState,...d.stages,d.periodMs,d.eventAgeMs,
    d.predictionError,d.controlSequence,d.windowTicks,d.windowMs,d.windowReasons,...d.counts,d.generation,
    d.referenceAmplitude,d.amplitude,d.speed,d.rejectReason,d.primary];
}
