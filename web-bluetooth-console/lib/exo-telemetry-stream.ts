import {validateResetSummary,validateAfoSummary,type PrioritySummaryPacket,type ResetPair,type AfoSummaryPair} from "./exo-priority-summary.ts";
import {validateBleImuReadings,type BleImuReading} from "./exo-ble-imu.ts";
import {AfoAuxAssembler,validateAfoAuxFrame,type AfoAuxPacket,type AfoAuxPair} from "./exo-afo-auxiliary.ts";
import {validatePhaseDynamics,type PhaseDynamicsPair,type PhaseDynamicsPacket} from "./exo-phase-dynamics.ts";
import {validatePhaseCore,type PhaseCore,type PhaseCorePacket} from "./exo-phase-core.ts";
import {PhaseTraceAssembler,validatePhaseTracePair,PHASE_TRACE_CSV_FIELDS,phaseTraceCsvValues,type PhaseTracePacket,type PhaseTraceWords} from "./exo-phase-trace.ts";
import {ControlHealthAssembler,HEALTH_CSV_FIELDS,healthCsvValues,type ControlHealthPacket} from "./exo-control-health.ts";
import {AssistDiagnosticAssembler, DIAGNOSTIC_CSV_FIELDS, diagnosticCsvValues, type AssistDiagnosticPacket} from "./exo-assist-diagnostic.ts";
import {
  TelemetryChannel,
  type TelemetrySamplePacket,
} from "./exo-ble-protocol.ts";

/**
 * 页面图表和导出使用的“完整采样时刻”。固件会把同一时刻拆成最多7个
 * Notify；累加器依据 streamSequence + sampleSequence 把它们重新拼起来。
 */
export type TelemetrySamplePoint = {
  // Host-timed BLE reads associated for storage, not sampled in this control frame.
  imuReadings?:BleImuReading[];
  resetSummary?:ResetPair;
  resetSummaryConflictMask?:number;
  afoSummary?:AfoSummaryPair;
  afoSummaryConflictMask?:number;
  afoAuxExpected?:boolean;
  afoAuxWords?:AfoAuxPair;
  afoAuxConflictMask?:number;
  phaseDynamics?:PhaseDynamicsPair;
  phaseDynamicsConflictMask?:number;
  phaseCore?:PhaseCore|null;
  phaseCoreConflict?:boolean;
  phaseTraceExpected?:boolean;
  phaseTraceWords?:PhaseTraceWords;
  phaseTraceConflictMask?:number;
  healthExpected?:boolean;
  controlHealthWords?:number[];
  diagnosticExpected?:boolean;
  assistDiagnosticWords?:number[][];
  webSession: number;
  streamSequence: number;
  sampleSequence: number;
  timestampMs: number;
  receivedIsoTime: string;
  receivedChannelMask: number;
  outputAllowed: boolean;
  realOutputEnabled: boolean;
  systemState: number;
  droppedSincePrevious: boolean;
  activationEpochLow16: number;
  leftPositionDeg: number | null;
  rightPositionDeg: number | null;
  leftVelocityDegS: number | null;
  rightVelocityDegS: number | null;
  leftMotorTorqueNm: number | null;
  rightMotorTorqueNm: number | null;
  leftTimePhasePercent?:number|null;
  rightTimePhasePercent?:number|null;
  leftGeometryPhasePercent?:number|null;
  rightGeometryPhasePercent?:number|null;
  leftPhasePercent: number | null;
  rightPhasePercent: number | null;
  leftAssistSuggestionNm: number | null;
  rightAssistSuggestionNm: number | null;
  leftConfidencePercent: number | null;
  rightConfidencePercent: number | null;
  leftAppliedTorqueNm: number | null;
  rightAppliedTorqueNm: number | null;
};

export type TelemetryAccumulatorStats = {
  packetCount: number;
  uniqueSampleCount: number;
  duplicateChannelCount: number;
  webMissingSampleCount: number;
  sentinelMismatchCount: number;
};

export type TelemetryAcceptResult = {
  sample: TelemetrySamplePoint;
  isNewSample: boolean;
  stats: TelemetryAccumulatorStats;
};

function emptySample(packet: TelemetrySamplePacket): TelemetrySamplePoint {
  return {
    webSession: 0, // 页面收包时赋予本次BLE会话；该字段不是设备协议字段。
    streamSequence: packet.streamSequence,
    sampleSequence: packet.sampleSequence,
    timestampMs: packet.timestampMs,
    receivedIsoTime: new Date().toISOString(),
    receivedChannelMask: 0,
    outputAllowed: packet.outputAllowed,
    realOutputEnabled: packet.realOutputEnabled,
    systemState: packet.systemState,
    droppedSincePrevious: packet.droppedSincePrevious,
    activationEpochLow16: packet.activationEpochLow16,
    leftPositionDeg: null,
    rightPositionDeg: null,
    leftVelocityDegS: null,
    rightVelocityDegS: null,
    leftMotorTorqueNm: null,
    rightMotorTorqueNm: null,
    leftPhasePercent: null,
    rightPhasePercent: null,
    leftAssistSuggestionNm: null,
    rightAssistSuggestionNm: null,
    leftConfidencePercent: null,
    rightConfidencePercent: null,
    leftAppliedTorqueNm: null,
    rightAppliedTorqueNm: null,
  };
}

/**
 * 无符号32位序号允许自然回绕。大于半圈的“倒退”视为旧包，不把它误算成
 * 数十亿个丢包；正常向前跳跃才累计网页观察到的缺口。
 */
function forwardSequenceGap(previous: number, current: number): number | null {
  const distance = (current - previous) >>> 0;
  if (distance === 0) return 0;
  if (distance >= 0x8000_0000) return null;
  return Math.max(0, distance - 1);
}

export class TelemetryStreamAccumulator {
  private readonly recent = new Map<string, TelemetrySamplePoint>();
  private currentStream: number | null = null;
  private diagnostic=new AssistDiagnosticAssembler();
  private health=new ControlHealthAssembler();
  private trace=new PhaseTraceAssembler();
  private auxiliary=new AfoAuxAssembler();
  private latestSampleSequence: number | null = null;
  private stats: TelemetryAccumulatorStats = {
    packetCount: 0,
    uniqueSampleCount: 0,
    duplicateChannelCount: 0,
    webMissingSampleCount: 0,
    sentinelMismatchCount: 0,
  };

  reset(): void {
    this.recent.clear();this.diagnostic.reset();this.health.reset();this.trace.reset();this.auxiliary.reset();
    this.currentStream = null;
    this.latestSampleSequence = null;
    this.stats = {
      packetCount: 0,
      uniqueSampleCount: 0,
      duplicateChannelCount: 0,
      webMissingSampleCount: 0,
      sentinelMismatchCount: 0,
    };
  }

  snapshotStats(): TelemetryAccumulatorStats {
    return { ...this.stats };
  }

  acceptImuReading(reading:BleImuReading):TelemetryAcceptResult|null {
    validateBleImuReadings([reading]);
    const sample=this.recent.get(`${this.currentStream}:${this.latestSampleSequence}`);
    if(!sample)return null;
    const received=Date.parse(sample.receivedIsoTime);
    if(!Number.isFinite(received)||reading.receivedMs<received||reading.receivedMs-received>1500)return null;
    const old=sample.imuReadings??[];
    if(old.length>=16||old.some(r=>r.page===reading.page&&r.requestStartedMs===reading.requestStartedMs&&r.receivedMs===reading.receivedMs))return null;
    sample.imuReadings=[...old,{...reading,values:[...reading.values]}];
    return {sample:{...sample},isNewSample:false,stats:this.snapshotStats()};
  }
  private checkAuxFrame(sample:TelemetrySamplePoint) {
    if(!sample.afoAuxWords)return;
    try{validateAfoAuxFrame(sample.afoAuxWords,sample.timestampMs,sample.phaseTraceWords);}catch {
      sample.afoAuxWords=[null,null];sample.afoAuxConflictMask=3;
    }
  }
  acceptPrioritySummary(packet:PrioritySummaryPacket):TelemetryAcceptResult|null {
    if(packet.streamSequence!==this.currentStream)return null;
    const sample=this.recent.get(`${packet.streamSequence}:${packet.sampleSequence}`);
    if(!sample?.phaseTraceExpected)return null;
    const reset=packet.kind==='resetSummary',key=reset?'resetSummary':'afoSummary',conflicts=reset?'resetSummaryConflictMask':'afoSummaryConflictMask';
    if(!reset&&!sample.afoAuxExpected||(sample[conflicts]??0)&(1<<packet.side))return null;
    if(reset)validateResetSummary(packet.summary);else validateAfoSummary(packet.summary);
    const pair=[...(sample[key]??[null,null])] as ResetPair|AfoSummaryPair,old=pair[packet.side];
    const conflict=(!reset&&sample.timestampMs!==packet.summary.outputMs)||
      (reset&&(packet.summary.flags&64)&&((sample.timestampMs-packet.summary.resetMs)>>>0)>=0x80000000)||
      (old&&JSON.stringify(old)!==JSON.stringify(packet.summary));
    if(conflict){sample[conflicts]=(sample[conflicts]??0)|(1<<packet.side);pair[packet.side]=null;}
    else pair[packet.side]={...packet.summary};
    if(reset)sample.resetSummary=pair as ResetPair;else sample.afoSummary=pair as AfoSummaryPair;
    return {sample:{...sample},isNewSample:false,stats:this.snapshotStats()};
  }
  acceptAfoAux(packet:AfoAuxPacket):TelemetryAcceptResult|null {
    if(packet.streamSequence!==this.currentStream)return null;
    const sample=this.recent.get(`${packet.streamSequence}:${packet.sampleSequence}`);
    if(!sample?.afoAuxExpected||((sample.afoAuxConflictMask??0)&(1<<packet.side)))return null;
    const result=this.auxiliary.accept(packet);if(!result)return null;
    const pair:AfoAuxPair=[...(sample.afoAuxWords??[null,null])];pair[packet.side]=result.words;
    if(result.conflict)sample.afoAuxConflictMask=(sample.afoAuxConflictMask??0)|(1<<packet.side);
    sample.afoAuxWords=pair;this.checkAuxFrame(sample);
    return {sample:{...sample},isNewSample:false,stats:this.snapshotStats()};
  }
  acceptPhaseDynamics(packet:PhaseDynamicsPacket):TelemetryAcceptResult|null {
    if(packet.streamSequence!==this.currentStream||packet.side<0||packet.side>1)return null;
    const sample=this.recent.get(`${packet.streamSequence}:${packet.sampleSequence}`);
    if(!sample?.phaseTraceExpected||(sample.phaseDynamicsConflictMask??0)&(1<<packet.side))return null;
    validatePhaseDynamics(packet.dynamics);
    const pair:PhaseDynamicsPair=[...(sample.phaseDynamics??[null,null])],old=pair[packet.side];
    const conflict=sample.timestampMs!==packet.timestampMs||old&&Object.keys(old).some(k=>old[k as keyof typeof old]!==packet.dynamics[k as keyof typeof old]);
    if(conflict){sample.phaseDynamicsConflictMask=(sample.phaseDynamicsConflictMask??0)|(1<<packet.side);pair[packet.side]=null;}
    else pair[packet.side]={...packet.dynamics};
    sample.phaseDynamics=pair;
    return {sample:{...sample},isNewSample:false,stats:this.snapshotStats()};
  }
  acceptPhaseCore(packet:PhaseCorePacket):TelemetryAcceptResult|null {
    if(packet.streamSequence!==this.currentStream)return null;
    const sample=this.recent.get(`${packet.streamSequence}:${packet.sampleSequence}`);
    if(!sample?.phaseTraceExpected)return null;
    if(sample.phaseCoreConflict)return null;
    const previous=sample.phaseCore;
    const conflict=sample.timestampMs!==packet.timestampMs||sample.activationEpochLow16!==packet.activationEpochLow16||
      previous&&(previous.flags!==packet.core.flags||previous.leftPhasePercent!==packet.core.leftPhasePercent||previous.rightPhasePercent!==packet.core.rightPhasePercent);
    if(conflict){sample.phaseCoreConflict=true;sample.phaseCore=null;}
    else {validatePhaseCore(packet.core);sample.phaseCore={...packet.core};}
    return {sample:{...sample},isNewSample:false,stats:this.snapshotStats()};
  }
  acceptPhaseTrace(packet:PhaseTracePacket):TelemetryAcceptResult|null {
    if(packet.streamSequence!==this.currentStream)return null;
    const sample=this.recent.get(`${packet.streamSequence}:${packet.sampleSequence}`);
    if(!sample?.phaseTraceExpected)return null;
    const result=this.trace.accept(packet);if(!result)return null;
    const words:PhaseTraceWords=[...(sample.phaseTraceWords??[null,null])];
    words[packet.side]=result.words;
    if(result.conflict)sample.phaseTraceConflictMask=(sample.phaseTraceConflictMask??0)|(1<<packet.side);
    try{validatePhaseTracePair(words);}catch {
      words[0]=words[1]=null;sample.phaseTraceConflictMask=3;
    }
    if(sample.phaseTraceConflictMask)for(let i=0;i<2;i++)if(sample.phaseTraceConflictMask&(1<<i))words[i]=null;
    sample.phaseTraceWords=words;this.checkAuxFrame(sample);
    return {sample:{...sample},isNewSample:false,stats:this.snapshotStats()};
  }
  acceptHealth(packet:ControlHealthPacket):TelemetryAcceptResult|null {
    if(packet.streamSequence!==this.currentStream)return null;
    const sample=this.recent.get(`${packet.streamSequence}:${packet.sampleSequence}`);
    if(!sample?.healthExpected)return null;const words=this.health.accept(packet);if(!words)return null;
    sample.controlHealthWords=words;return {sample:{...sample},isNewSample:false,stats:this.snapshotStats()};
  }
  acceptDiagnostic(packet:AssistDiagnosticPacket):TelemetryAcceptResult|null {
    if(packet.streamSequence!==this.currentStream)return null;
    const sample=this.recent.get(`${packet.streamSequence}:${packet.sampleSequence}`);
    if(!sample?.diagnosticExpected)return null;
    const words=this.diagnostic.accept(packet);if(!words)return null;
    sample.assistDiagnosticWords=words;
    return {sample:{...sample},isNewSample:false,stats:this.snapshotStats()};
  }
  accept(packet: TelemetrySamplePacket): TelemetryAcceptResult {
    this.stats.packetCount += 1;
    if (packet.sentinelMismatch) this.stats.sentinelMismatchCount += 1;

    if (this.currentStream !== packet.streamSequence) {
      this.currentStream = packet.streamSequence;
      this.latestSampleSequence = null;
      this.recent.clear();this.diagnostic.reset();this.health.reset();this.trace.reset();this.auxiliary.reset();
    }

    const key = `${packet.streamSequence}:${packet.sampleSequence}`;
    let sample = this.recent.get(key);
    const isNewSample = sample === undefined;
    if (!sample) {
      sample = emptySample(packet);
      this.recent.set(key, sample);
      this.stats.uniqueSampleCount += 1;

      if (this.latestSampleSequence !== null) {
        const gap = forwardSequenceGap(this.latestSampleSequence, packet.sampleSequence);
        if (gap !== null) {
          this.stats.webMissingSampleCount += gap;
          if (gap > 0 || packet.sampleSequence !== this.latestSampleSequence) {
            this.latestSampleSequence = packet.sampleSequence;
          }
        }
      } else {
        this.latestSampleSequence = packet.sampleSequence;
      }

      // 正常固件会连续发送同一样本的通道，保留最近8个即可兼容少量乱序，
      // 同时避免一个长时间连接让 Map 无界增长。
      if (this.recent.size > 8) {
        const oldest = this.recent.keys().next().value as string | undefined;
        if (oldest !== undefined) this.recent.delete(oldest);
      }
    } else if ((sample.receivedChannelMask & packet.channel) !== 0) {
      this.stats.duplicateChannelCount += 1;
    }

    if(packet.afoAuxExpected)sample.afoAuxExpected=true;
    if(packet.phaseTraceExpected)sample.phaseTraceExpected=true;
    if(packet.healthExpected)sample.healthExpected=true;
    if(packet.diagnosticExpected)sample.diagnosticExpected=true;
    sample.receivedChannelMask |= packet.channel;
    sample.outputAllowed = packet.outputAllowed;
    sample.realOutputEnabled = packet.realOutputEnabled;
    sample.systemState = packet.systemState;
    sample.droppedSincePrevious ||= packet.droppedSincePrevious;
    sample.activationEpochLow16 = packet.activationEpochLow16;

    switch (packet.channel) {
      case TelemetryChannel.POSITION:
        sample.leftPositionDeg = packet.leftValue;
        sample.rightPositionDeg = packet.rightValue;
        break;
      case TelemetryChannel.VELOCITY:
        sample.leftVelocityDegS = packet.leftValue;
        sample.rightVelocityDegS = packet.rightValue;
        break;
      case TelemetryChannel.MOTOR_TORQUE:
        sample.leftMotorTorqueNm = packet.leftValue;
        sample.rightMotorTorqueNm = packet.rightValue;
        break;
      case TelemetryChannel.PHASE_TIME:
        sample.leftTimePhasePercent=packet.leftValue;sample.rightTimePhasePercent=packet.rightValue;break;
      case TelemetryChannel.PHASE_GEOMETRY:
        sample.leftGeometryPhasePercent=packet.leftValue;sample.rightGeometryPhasePercent=packet.rightValue;break;
      case TelemetryChannel.GAIT_PHASE:
        sample.leftPhasePercent = packet.leftValue;
        sample.rightPhasePercent = packet.rightValue;
        break;
      case TelemetryChannel.ASSIST_SUGGESTION:
        sample.leftAssistSuggestionNm = packet.leftValue;
        sample.rightAssistSuggestionNm = packet.rightValue;
        break;
      case TelemetryChannel.GAIT_CONFIDENCE:
        sample.leftConfidencePercent = packet.leftValue;
        sample.rightConfidencePercent = packet.rightValue;
        break;
      case TelemetryChannel.APPLIED_TORQUE:
        sample.leftAppliedTorqueNm = packet.leftValue;
        sample.rightAppliedTorqueNm = packet.rightValue;
        break;
    }

    return {
      // React 状态必须拿到副本；后续通道到达时，累加器仍会继续修改内部对象。
      sample: { ...sample },
      isNewSample,
      stats: this.snapshotStats(),
    };
  }
}

const csvColumns: Array<keyof TelemetrySamplePoint> = [
  "webSession",
  "streamSequence",
  "sampleSequence",
  "timestampMs",
  "receivedIsoTime",
  "receivedChannelMask",
  "outputAllowed",
  "realOutputEnabled",
  "systemState",
  "droppedSincePrevious",
  "activationEpochLow16",
  "leftPositionDeg",
  "rightPositionDeg",
  "leftVelocityDegS",
  "rightVelocityDegS",
  "leftMotorTorqueNm",
  "rightMotorTorqueNm",
  "leftTimePhasePercent", "rightTimePhasePercent", "leftGeometryPhasePercent", "rightGeometryPhasePercent",
  "leftPhasePercent",
  "rightPhasePercent",
  "leftConfidencePercent",
  "rightConfidencePercent",
  "leftAssistSuggestionNm",
  "rightAssistSuggestionNm",
  "leftAppliedTorqueNm",
  "rightAppliedTorqueNm",
];

function csvCell(value: TelemetrySamplePoint[keyof TelemetrySamplePoint]): string {
  if (value == null) return "";
  const text = String(value);
  return /[",\r\n]/.test(text) ? `"${text.replaceAll('"', '""')}"` : text;
}

export function telemetrySamplesToCsv(samples: readonly TelemetrySamplePoint[]): string {
  const imu=samples.some(s=>s.imuReadings?.length);
  const priority=samples.some(s=>s.resetSummary||s.afoSummary||s.resetSummaryConflictMask||s.afoSummaryConflictMask);
  const auxiliary=samples.some(s=>s.afoAuxExpected||s.afoAuxWords);
  const dynamics=samples.some(s=>s.phaseDynamics!==undefined||s.phaseDynamicsConflictMask);
  const core=samples.some(s=>s.phaseCore!==undefined||s.phaseCoreConflict);
  const diagnostic=samples.some(s=>s.diagnosticExpected||s.assistDiagnosticWords);
  const trace=samples.some(s=>s.phaseTraceExpected||s.phaseTraceWords);
  const health=samples.some(s=>s.healthExpected||s.controlHealthWords);
  const extra=['diagnosticExpected','assistDiagnosticWords',...['left','right'].flatMap(s=>DIAGNOSTIC_CSV_FIELDS.map(f=>s+'Sync'+f))];
  const rows = [[...csvColumns,...(priority?["resetSummary","resetSummaryConflictMask","afoSummary","afoSummaryConflictMask"]:[]),...(imu?["imuReadings"]:[]),...(dynamics?['phaseDynamics','phaseDynamicsConflictMask']:[]),...(core?['phaseCore','phaseCoreConflict']:[]),...(diagnostic?extra:[]),...(health?HEALTH_CSV_FIELDS:[]),...(trace?PHASE_TRACE_CSV_FIELDS:[]),...(auxiliary?["afoAuxExpected","afoAuxConflictMask","afoAuxWords"]:[])].join(",")];
  for (const sample of samples) {
    const values=csvColumns.map(column=>csvCell(sample[column]));
    if(priority)values.push(csvCell(sample.resetSummary?JSON.stringify(sample.resetSummary):''),csvCell(sample.resetSummaryConflictMask??0),csvCell(sample.afoSummary?JSON.stringify(sample.afoSummary):''),csvCell(sample.afoSummaryConflictMask??0));
    if(imu)values.push(csvCell(sample.imuReadings?JSON.stringify(sample.imuReadings):''));
    if(dynamics)values.push(csvCell(sample.phaseDynamics?JSON.stringify(sample.phaseDynamics):''),csvCell(sample.phaseDynamicsConflictMask??0));
    if(core)values.push(csvCell(sample.phaseCore?JSON.stringify(sample.phaseCore):''),csvCell(sample.phaseCoreConflict??false));
    if(diagnostic)values.push(csvCell(sample.diagnosticExpected??false),csvCell(sample.assistDiagnosticWords?JSON.stringify(sample.assistDiagnosticWords):''),
      ...[0,1].flatMap(i=>diagnosticCsvValues(sample.assistDiagnosticWords?.[i]).map(v=>csvCell(v))));
    if(health)values.push(...healthCsvValues(sample.healthExpected,sample.controlHealthWords).map(csvCell));
    if(trace)values.push(...phaseTraceCsvValues(sample.phaseTraceExpected,sample.phaseTraceConflictMask,sample.phaseTraceWords).map(csvCell));
    if(auxiliary)values.push(csvCell(sample.afoAuxExpected??false),csvCell(sample.afoAuxConflictMask??0),csvCell(sample.afoAuxWords?JSON.stringify(sample.afoAuxWords):''));
    rows.push(values.join(','));
  }
  return `${rows.join("\r\n")}\r\n`;
}

export function telemetrySamplesToJsonl(samples: readonly TelemetrySamplePoint[]): string {
  return samples.map((sample) => JSON.stringify(sample)).join("\n") + (samples.length ? "\n" : "");
}
