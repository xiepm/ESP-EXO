import {decodeAfoAux} from "./exo-afo-auxiliary.ts";
import { TelemetryChannel } from "./exo-ble-protocol.ts";
import type { TelemetrySamplePoint } from "./exo-telemetry-stream.ts";
import {decodePhaseTrace} from './exo-phase-trace.ts';

export const SCOPE_BUFFER_SAMPLES = 640; // 30秒×20 Hz，并留少量通道组装余量。
export const WALKING_SCOPE_MASK = TelemetryChannel.POSITION | TelemetryChannel.VELOCITY |
  TelemetryChannel.MOTOR_TORQUE |
  TelemetryChannel.GAIT_PHASE | TelemetryChannel.GAIT_CONFIDENCE |
  TelemetryChannel.ASSIST_SUGGESTION | TelemetryChannel.APPLIED_TORQUE;
type ValueField = keyof Pick<TelemetrySamplePoint, "leftPositionDeg" | "rightPositionDeg" |
  "leftVelocityDegS" | "rightVelocityDegS" | "leftMotorTorqueNm" | "rightMotorTorqueNm" |
  "leftTimePhasePercent" | "rightTimePhasePercent" | "leftGeometryPhasePercent" | "rightGeometryPhasePercent" |
  "leftPhasePercent" | "rightPhasePercent" | "leftConfidencePercent" | "rightConfidencePercent" |
  "leftAssistSuggestionNm" | "rightAssistSuggestionNm" | "leftAppliedTorqueNm" | "rightAppliedTorqueNm">;
export type ScopeChannel = { bit: number; title: string; unit: string; left: ValueField;
  right: ValueField; range: readonly [number, number]; minimumSpan: number; unavailable: string;
  traceKind?:'prediction'|'permission'|'frequency'|'frequencyRate'|'uncertainty'|'afoReference'|'afoFrequency'|'afoRate'|'afoReconstruction'|'afoResidual'|'afoRms' };
export function isAfoChannel(c:ScopeChannel){return c.traceKind?.startsWith('afo')??false;}
function afoState(s:TelemetrySamplePoint,side:'left'|'right'){const i=side==='left'?0:1,w=s.afoAuxWords?.[i];return w&&!((s.afoAuxConflictMask??0)&(1<<i))?decodeAfoAux(w):null;}
export function isDynamicsChannel(c:ScopeChannel) {return ['frequency','frequencyRate','uncertainty'].includes(c.traceKind??'');}
export const SCOPE_CHANNELS: readonly ScopeChannel[] = [
  {bit:1,title:"髋角度",unit:"°",left:"leftPositionDeg",right:"rightPositionDeg",range:[-30,60],minimumSpan:10,unavailable:"等待有效关节角度；检查反馈及穿戴零位"},
  {bit:2,title:"髋角速度",unit:"°/s",left:"leftVelocityDegS",right:"rightVelocityDegS",range:[-120,120],minimumSpan:20,unavailable:"等待有效关节角速度"},
  {bit:8,title:"步态相位 · 最终有效参考",unit:"%",left:"leftPhasePercent",right:"rightPhasePercent",range:[0,100],minimumSpan:100,unavailable:"最终参考无效；查看逐帧原因"},
  {bit:512,title:"步态相位 · 内部估计",unit:"%",left:"leftPhasePercent",right:"rightPhasePercent",range:[0,100],minimumSpan:100,unavailable:"无同帧内部估计；重捕获或追溯缺失",traceKind:'prediction'},
  {bit:1024,title:"相位层助力许可",unit:"0 禁止 / 1 允许",left:"leftPhasePercent",right:"rightPhasePercent",range:[0,1],minimumSpan:1,unavailable:"同帧许可未记录；缺失不等于禁止",traceKind:'permission'},
  {bit:2048,title:"第二层 · 周期频率",unit:"Hz",left:"leftPhasePercent",right:"rightPhasePercent",range:[0,3],minimumSpan:.2,unavailable:"等待同帧动态状态",traceKind:'frequency'},
  {bit:4096,title:"第二层 · 频率变化率",unit:"Hz/s",left:"leftPhasePercent",right:"rightPhasePercent",range:[-2,2],minimumSpan:.2,unavailable:"需要连续完整周期；缺失不等于零",traceKind:'frequencyRate'},
  {bit:8192,title:"第二层 · 相位不确定性指标",unit:"百分点",left:"leftPhasePercent",right:"rightPhasePercent",range:[0,50],minimumSpan:5,unavailable:"等待同帧动态诊断；不是标定置信区间",traceKind:'uncertainty'},
  {bit:32,title:"相位质量（置信度）",unit:"%",left:"leftConfidencePercent",right:"rightConfidencePercent",range:[0,100],minimumSpan:100,unavailable:"等待有效输入；质量分数不是准确率"},
  {bit:16,title:"建议助力",unit:"N·m",left:"leftAssistSuggestionNm",right:"rightAssistSuggestionNm",range:[-5,5],minimumSpan:0.5,unavailable:"策略未产生有效建议；检查运行方式与事件门禁"},
  {bit:64,title:"实际加入命令的助力增量",unit:"N·m",left:"leftAppliedTorqueNm",right:"rightAppliedTorqueNm",range:[-5,5],minimumSpan:0.5,unavailable:"等待有效命令增量；该值并非实测人体力矩"},
  {bit:4,title:"电机反馈力矩",unit:"N·m",left:"leftMotorTorqueNm",right:"rightMotorTorqueNm",range:[-5,5],minimumSpan:0.5,unavailable:"等待电机估算反馈力矩；非独立力矩传感器"},
  {bit:128,title:"步态相位 · A 时间法",unit:"%",left:"leftTimePhasePercent",right:"rightTimePhasePercent",range:[0,100],minimumSpan:100,unavailable:"等待时间法相位"},
  {bit:256,title:"步态相位 · B 几何法",unit:"%",left:"leftGeometryPhasePercent",right:"rightGeometryPhasePercent",range:[0,100],minimumSpan:100,unavailable:"等待几何法相位"},
  {bit:16384,title:"步态相位 · AFO 参考（辅助）",unit:"%",left:"leftPhasePercent",right:"rightPhasePercent",range:[0,100],minimumSpan:100,unavailable:"AFO 无效、未映射或同帧分包缺失；不沿用旧值",traceKind:'afoReference'},
  {bit:32768,title:"辅助 AFO · 频率",unit:"Hz",left:"leftPhasePercent",right:"rightPhasePercent",range:[0,3],minimumSpan:0.2,unavailable:"AFO 无效、未映射或同帧分包缺失；不沿用旧值",traceKind:'afoFrequency'},
  {bit:65536,title:"辅助 AFO · 频率变化率",unit:"Hz/s",left:"leftPhasePercent",right:"rightPhasePercent",range:[-2,2],minimumSpan:0.2,unavailable:"AFO 无效、未映射或同帧分包缺失；不沿用旧值",traceKind:'afoRate'},
  {bit:131072,title:"辅助 AFO · 角度重建",unit:"°",left:"leftPhasePercent",right:"rightPhasePercent",range:[-30,60],minimumSpan:10,unavailable:"AFO 无效、未映射或同帧分包缺失；不沿用旧值",traceKind:'afoReconstruction'},
  {bit:262144,title:"辅助 AFO · 瞬时残差",unit:"°",left:"leftPhasePercent",right:"rightPhasePercent",range:[-20,20],minimumSpan:5,unavailable:"AFO 无效、未映射或同帧分包缺失；不沿用旧值",traceKind:'afoResidual'},
  {bit:524288,title:"辅助 AFO · 残差 RMS",unit:"°",left:"leftPhasePercent",right:"rightPhasePercent",range:[0,20],minimumSpan:5,unavailable:"AFO 无效、未映射或同帧分包缺失；不沿用旧值",traceKind:'afoRms'},
];
export type ScopePoint = { sample: TelemetrySamplePoint; seconds: number };
export function scopeValue(sample:TelemetrySamplePoint,channel:ScopeChannel,side:'left'|'right'):number|null {
  if(!channel.traceKind)return finiteScopeValue(sample[channel[side]]);
  if(isAfoChannel(channel)) {
    const i=side==='left'?0:1;
    if(channel.traceKind==='afoReference'||channel.traceKind==='afoFrequency') {
      if((sample.afoSummaryConflictMask??0)&(1<<i))return null;
      const summary=sample.afoSummary?.[i];
      if(summary) return summary.sampleAgeMs===null||(summary.flags&7)!==7?null:
        channel.traceKind==='afoReference'?summary.referencePercent:summary.frequencyHz;
    }
    const d=afoState(sample,side);if(!d||(d.flags&7)!==7)return null;
    if(channel.traceKind==='afoReference')return (d.flags&32)&&d.referencePhase!==null?d.referencePhase*100:null;
    if(!(d.flags&8))return null;
    return channel.traceKind==='afoFrequency'?d.frequencyHz:channel.traceKind==='afoRate'?(d.flags&128?d.frequencyRateHzS:null):channel.traceKind==='afoReconstruction'?d.reconstructedDeg:channel.traceKind==='afoResidual'?d.residualDeg:d.residualRmsDeg;
  }
  if(isDynamicsChannel(channel)) {
    const i=side==='left'?0:1;
    if((sample.phaseDynamicsConflictMask??0)&(1<<i))return null;
    const d=sample.phaseDynamics?.[i];
    if(d)return channel.traceKind==='frequency'?d.frequencyHz:channel.traceKind==='frequencyRate'?d.frequencyRateHzS:d.uncertaintyPercent;
    const w=sample.phaseTraceWords?.[i];if(!w)return null;
    const trace=decodePhaseTrace(w),dynamic=trace.dynamics;
    return channel.traceKind==='frequency'?trace.frequencyHz:channel.traceKind==='frequencyRate'?dynamic?.frequencyRateHzS??null:dynamic?.uncertaintyPercent??null;
  }
  if(sample.phaseCoreConflict)return null;
  if(sample.phaseCore) {
    const i=side==='left'?0:1;
    return channel.traceKind==='permission'?Number(Boolean(sample.phaseCore.flags&(1<<(i+2)))):
      side==='left'?sample.phaseCore.leftPhasePercent:sample.phaseCore.rightPhasePercent;
  }
  const words=sample.phaseTraceWords?.[side==='left'?0:1];
  if(!words)return null;
  const d=decodePhaseTrace(words);
  if(!(d.flags&1))return null;
  return channel.traceKind==='permission'?Number(Boolean(d.flags&16)):d.phase===null?null:d.phase*100;
}
/** Reference validity is independent of assistance permission. Never infer it
 * from a window-OR cycleWait/timeout flag when the current reference is valid. */
export function internalPhaseStatus(sample:TelemetrySamplePoint,side:'left'|'right') {
  const i=side==='left'?0:1, c=sample.phaseCore;
  if(sample.phaseCoreConflict)return {confirmed:false,label:'核心状态冲突'};
  if(c && c.flags&(1<<(i+4)))return {confirmed:true,label:'有效内部估计'};
  const w=sample.phaseTraceWords?.[i];
  if(!c&&w&&!((sample.phaseTraceConflictMask??0)&(1<<i))&&(decodePhaseTrace(w).flags&8))
    return {confirmed:true,label:'有效内部估计'};
  const d=(sample.phaseDynamicsConflictMask??0)&(1<<i)?null:sample.phaseDynamics?.[i];
  return {confirmed:false,label:d?.state===1?'获取中 · 尚未形成有效参考':
    d?.state===4?'复位后重捕获':d?.softTimeout?'预测延续 · 窗口内事件超时':
    d?.cycleWait?'预测延续 · 窗口内等待新周期确认':'内部诊断 · 参考无效或有效性未知'};
}
export function scopeResetMarkers(points:readonly ScopePoint[],windowSeconds:number) {
  const seen=new Set<string>();
  return points.flatMap(p=>(p.sample.resetSummary??[]).flatMap((r,side)=>{
    if(!r||!(r.flags&64)||((p.sample.resetSummaryConflictMask??0)&(1<<side)))return [];
    const age=(p.sample.timestampMs-r.resetMs)>>>0,seconds=p.seconds-age/1000;
    const key=`${p.sample.webSession}:${p.sample.streamSequence}:${side}:${r.count}:${r.resetMs}`;
    if(age>=0x80000000||seconds < -windowSeconds||seconds>0||seen.has(key))return [];
    seen.add(key);
    const reason=r.observationReasons&4096?'源采样间隔超过阈值':r.observationReasons&8192?'源角度跳变':
      r.estimatorReasons&16?'事件长期超时':'输入或估计状态异常';
    return [{key,side,seconds,reason,count:r.count}];
  }));
}

function received(sample:TelemetrySamplePoint,channel:ScopeChannel):boolean {
  if(isAfoChannel(channel))return Boolean(sample.afoAuxExpected);
  return channel.traceKind?Boolean(sample.phaseCore||sample.phaseCoreConflict||sample.phaseDynamics||sample.phaseDynamicsConflictMask||sample.phaseTraceWords?.some(Boolean)):(sample.receivedChannelMask&channel.bit)!==0;
}
export function finiteScopeValue(value: number | null | undefined): number | null {
  return typeof value === "number" && Number.isFinite(value) ? value : null;
}

/** 横轴使用主控采样时间，而非Notify到达顺序；32位毫秒自然回绕仍连续。 */
export function scopeWindow(samples: readonly TelemetrySamplePoint[], seconds: number): ScopePoint[] {
  if (!samples.length || !Number.isFinite(seconds) || seconds <= 0) return [];
  const stream = samples.at(-1)!.streamSequence;
  const session = samples.at(-1)!.webSession;
  let latest = samples.at(-1)!;
  for (const sample of samples) {
    const forward = (sample.sampleSequence - latest.sampleSequence) >>> 0;
    if (sample.webSession === session && sample.streamSequence === stream && forward > 0 && forward < 0x8000_0000) latest = sample;
  }
  return samples.filter((sample) => sample.webSession === session && sample.streamSequence === stream)
    .map((sample) => ({sample, seconds: ((latest.timestampMs - sample.timestampMs) >>> 0) === 0
      ? 0 : -((latest.timestampMs - sample.timestampMs) >>> 0) / 1000}))
    .filter((point) => point.seconds >= -seconds)
    .sort((a,b) => a.seconds - b.seconds);
}

/** 同一时刻分通道发送：最后一个尚未收到此通道的点不能擦掉已收到的读数。
 * 已收到但无效(null)则必须显示缺失，绝不拿旧有效值代替当前故障。 */
export function scopeLatest(points: readonly ScopePoint[], channel: ScopeChannel): ScopePoint | null {
  for (let i=points.length-1;i>=0;i--) {
    if (channel.traceKind || received(points[i].sample,channel)) return points[i];
  }
  return null;
}
export function scopeRange(points: readonly ScopePoint[], channel: ScopeChannel, auto: boolean): readonly [number,number] {
  if (!auto || channel.unit === "%" || channel.traceKind) return channel.range;
  const values = points.flatMap(({sample}) => [scopeValue(sample,channel,'left'),scopeValue(sample,channel,'right')])
    .filter((value): value is number => value !== null);
  if (!values.length) return channel.range;
  let low=Math.min(0,...values), high=Math.max(0,...values);
  const span=Math.max(channel.minimumSpan,high-low), midpoint=(low+high)/2;
  low=midpoint-span*0.6; high=midpoint+span*0.6;
  return [low,high];
}

export const SCOPE_PLOT = {left:56, right:708, top:16, bottom:202, width:720, height:240} as const;
export function scopeX(seconds: number, windowSeconds: number): number {
  return SCOPE_PLOT.left+(seconds+windowSeconds)/windowSeconds*(SCOPE_PLOT.right-SCOPE_PLOT.left);
}
export function scopeY(value: number, range: readonly [number,number]): number {
  return SCOPE_PLOT.bottom-(value-range[0])/(range[1]-range[0])*(SCOPE_PLOT.bottom-SCOPE_PLOT.top);
}

/** 按本通道的采样序号、有效性、坐标和时间断线。全局 dropped 标志也可能
 * 仅来自其他通道或追溯分包，不能擦掉本通道已连续收到的真实采样。 */
export function scopePaths(points: readonly ScopePoint[], channel: ScopeChannel, side: "left"|"right",
  windowSeconds: number, range: readonly [number,number], rateHz: number, predictionState?:"confirmed"|"unconfirmed"): string[] {
  const paths: string[]=[]; let path=""; let previous: ScopePoint|null=null;
  for (const point of points) {
    const value=scopeValue(point.sample,channel,side);
    const hasChannel=received(point.sample,channel);
    const broken=previous && ((point.sample.sampleSequence-previous.sample.sampleSequence)>>>0)!==1;
    const gap=previous && point.seconds-previous.seconds>Math.max(0.35,2.5/rateHz);
    const epoch=previous && point.sample.activationEpochLow16!==previous.sample.activationEpochLow16;
    const stateExcluded=predictionState && internalPhaseStatus(point.sample,side).confirmed!==(predictionState==="confirmed");
    if (!hasChannel || value===null || stateExcluded) { if(path) paths.push(path); path=""; previous=null; continue; }
    const prior=previous?scopeValue(previous.sample,channel,side):null;
    const wrap=([TelemetryChannel.GAIT_PHASE,TelemetryChannel.PHASE_TIME,TelemetryChannel.PHASE_GEOMETRY].some(bit=>bit===channel.bit)||channel.traceKind==='prediction'||channel.traceKind==='afoReference') && prior!==null && prior-value>50;
    const compactChannel=channel.traceKind==='afoReference'||channel.traceKind==='afoFrequency';
    const sideIndex=side==='left'?0:1;
    const compact=compactChannel?point.sample.afoSummary?.[sideIndex]:null;
    const prevCompact=previous&&compactChannel?previous.sample.afoSummary?.[sideIndex]:null;
    const compactBreak=compact&&(Boolean(compact.windowFlags&(channel.traceKind==='afoReference'?31:27))||
      previous&&!prevCompact||prevCompact&&(((compact.outputMs-prevCompact.outputMs)>>>0)-(compact.sampleAgeMs??0)+(prevCompact.sampleAgeMs??0)<=0));
    const aux=!compact&&isAfoChannel(channel)?afoState(point.sample,side):null;
    const prevAux=previous&&isAfoChannel(channel)?afoState(previous.sample,side):null;
    const auxBreak=aux&&(Boolean(aux.windowFlags&(channel.traceKind==='afoReference'?31:27))||prevAux&&(aux.generation!==prevAux.generation||aux.sourceEpoch!==prevAux.sourceEpoch||aux.positionEpoch!==prevAux.positionEpoch||aux.sampleUs<=prevAux.sampleUs||aux.sampleUs-prevAux.sampleUs>Math.max(350000,2500000/rateHz)));
    const reset=previous && [8,128,256,512].includes(channel.bit) && (()=>{
      const now=point.sample.resetSummary?.[sideIndex], before=previous.sample.resetSummary?.[sideIndex];
      if(!now||!(now.flags&64)||((point.sample.resetSummaryConflictMask??0)&(1<<sideIndex)))return false;
      const age=(point.sample.timestampMs-now.resetMs)>>>0;
      return age<((point.sample.timestampMs-previous.sample.timestampMs)>>>0) &&
        (!before||now.count!==before.count||now.resetMs!==before.resetMs);
    })();
    if (broken || gap || epoch || wrap || reset || auxBreak || compactBreak || (previous&&Boolean(compact)!==Boolean(prevCompact))) { if(path) paths.push(path); path=""; }
    const xy=`${scopeX(point.seconds+(compact?-(compact.sampleAgeMs??0)/1000:aux?(aux.sampleUs-aux.outputUs)/1e6:0),windowSeconds).toFixed(2)},${scopeY(value,range).toFixed(2)}`;
    path+=path&&channel.traceKind==='permission'?` H${scopeX(point.seconds,windowSeconds).toFixed(2)} V${scopeY(value,range).toFixed(2)}`:`${path?" L":"M"}${xy}`; previous=point;
  }
  if(path) paths.push(path);
  return paths;
}
export function scopeNearest(points: readonly ScopePoint[], channel: ScopeChannel, seconds: number, rateHz: number): ScopePoint|null {
  const candidates=points.filter(({sample}) => channel.traceKind || received(sample,channel));
  let closest: ScopePoint|null=null;
  for(const point of candidates) if(!closest || Math.abs(point.seconds-seconds)<Math.abs(closest.seconds-seconds)) closest=point;
  return closest && Math.abs(closest.seconds-seconds)<=Math.max(0.15,1.5/rateHz) ? closest : null;
}
export function scopeReceptionState(connected: boolean, streaming: boolean, lastReceivedMs: number|null,
  nowMs: number): "disconnected"|"stopped"|"waiting"|"stale"|"live" {
  if(!connected) return "disconnected";
  if(!streaming) return "stopped";
  if(lastReceivedMs===null) return "waiting";
  return nowMs-lastReceivedMs>1500 ? "stale" : "live";
}
export function shouldStartScope(input: {livePanel:boolean;connected:boolean;ready:boolean;compatible:boolean;
  automatic:boolean;streaming:boolean|null;busy:boolean;session:number;attempted:number|null}): boolean {
  return input.livePanel && input.connected && input.ready && input.compatible && input.automatic &&
    input.streaming===false && !input.busy && input.session!==input.attempted;
}

/** Explain an absent current value without inventing a replacement. */
export function scopeMissingReason(sample:TelemetrySamplePoint|null,channel:ScopeChannel,side:'left'|'right'):string|null {
 if(!sample||scopeValue(sample,channel,side)!==null)return null;
 if(isAfoChannel(channel)){
  const i=side==='left'?0:1;
  if(channel.traceKind==='afoReference'||channel.traceKind==='afoFrequency') {
   if((sample.afoSummaryConflictMask??0)&(1<<i))return 'AFO 摘要冲突';
   const d=sample.afoSummary?.[i];
   if(d)return !(d.flags&1)?'AFO 当前快照不可用':!(d.flags&2)?'AFO 输入无效':!(d.flags&4)||d.sampleAgeMs===null?'AFO 数据过期或样本时间未知':!(d.flags&8)?'AFO 尚未初始化':channel.traceKind==='afoReference'?'AFO 未跟踪或事件参考未映射':'AFO 频率无效';
  }
  const d=afoState(sample,side);return !d?((sample.afoAuxConflictMask??0)?'AFO 分包冲突':'AFO 未记录 / 分包未收齐'):channel.traceKind==='afoRate'?'初始化或缺少有效源时间间隔':'AFO 状态无效或参考尚未映射';}
 if(channel.traceKind) {
  if(isDynamicsChannel(channel))return (sample.phaseDynamicsConflictMask??0)&(1<<(side==='left'?0:1))?'动态状态冲突':'动态状态缺失或尚无连续周期';
  if(sample.phaseCoreConflict)return '核心状态冲突';
  if(sample.phaseCore)return '估计器未定相';
  const w=sample.phaseTraceWords?.[side==='left'?0:1];
  return w?'估计器未定相':'追溯缺失';
 }
 return channel.bit===8?'参考无效 / 未收到':channel.bit===128||channel.bit===256?'观测无效 / 未收到':null;
}
