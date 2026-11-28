import {validatePriorityPair,type ResetPair,type AfoSummaryPair} from "./exo-priority-summary.ts";
import {validateBleImuReadings} from "./exo-ble-imu.ts";
import {validateAfoAuxPair,validateAfoAuxFrame} from "./exo-afo-auxiliary.ts";
import {validatePhaseDynamicsPair} from "./exo-phase-dynamics.ts";
import {validatePhaseCore} from "./exo-phase-core.ts";
import {validatePhaseTracePair} from "./exo-phase-trace.ts";
import {validateHealthWords} from "./exo-control-health.ts";
import {validateDiagnosticWords} from "./exo-assist-diagnostic.ts";
import { gaitOriginForFirmware, gaitOriginForContext } from "./exo-gait-convention.ts";
import type { TelemetrySamplePoint } from "./exo-telemetry-stream.ts";
import type { RecordingEvent } from "./exo-walk-recording.ts";
import { SCOPE_CHANNELS, type ScopePoint } from "./exo-scope.ts";
import { validateGaitBundle, type GaitRecord, type GaitRecordPoint } from "./exo-gait-history.ts";

export const MAX_PLAYBACK_BYTES = 64 * 1024 * 1024;
const MAX_ROWS = 200000;
const MAX_SAMPLES = 72000;
type Row = Record<string, unknown>;
export type PlaybackMarker = { seconds: number; label: string; hostTime: string };
export type PlaybackSegment = {
  samples: TelemetrySamplePoint[]; times: number[]; duration: number;
  rateHz: number; channelMask: number; markers: PlaybackMarker[];
};
export type RecordingPlayback = {
  clockLabel?: string;
  phaseOrigin?:number; name: string; segments: PlaybackSegment[]; sampleCount: number;
  diagnosticCount: number; warnings: string[];
};

/** Older status snapshots use host receive time, not a device telemetry clock. */
export function buildGaitPlayback(record: GaitRecord, points: readonly GaitRecordPoint[]): RecordingPlayback {
  if (!points.length) throw new Error("这条记录没有采样点，无法回放；仍可导出原始记录");
  const first = Date.parse(points[0].receivedIso);
  const rows = points.map((point, index) => ({
    webSession: 0, streamSequence: 0, sampleSequence: index,
    timestampMs: Date.parse(point.receivedIso) - first, receivedIsoTime: point.receivedIso,
    receivedChannelMask: 1 | 2 | 8 | 32,
    outputAllowed: false, realOutputEnabled: false, systemState: point.systemState,
    droppedSincePrevious: false, activationEpochLow16: 0,
    leftPositionDeg: point.leftAngleDeg, rightPositionDeg: point.rightAngleDeg,
    leftVelocityDegS: point.leftVelocityDegS, rightVelocityDegS: point.rightVelocityDegS,
    leftPhasePercent: point.leftPhasePercent, rightPhasePercent: point.rightPhasePercent,
    leftConfidencePercent: point.confidencePercent, rightConfidencePercent: point.confidencePercent,
  }));
  const result = buildRecordingPlayback(`步态快照 · ${new Date(record.startedIso).toLocaleString("zh-CN")}`, rows);
  result.phaseOrigin = record.phaseOrigin === "INITIAL_CONTACT_ESTIMATE" ? 3 : record.phaseOrigin === "HIP_FLEXION_PEAK" ? 1 : 0;
  result.clockLabel = "主机接收时间";
  result.warnings.unshift("此记录为约1 Hz的状态快照，时间轴使用主机接收时间；两侧质量来自同一个综合值。未采集力矩、助力增量和输出许可，不补齐缺失数据。");
  return result;
}
function object(value: unknown): value is Row {
  return typeof value === "object" && value !== null && !Array.isArray(value);
}
function number(value: unknown, name: string): number {
  if (value === "" || value == null || (typeof value === "string" && !value.trim()) || (typeof value !== "number" && typeof value !== "string") ||
      !Number.isFinite(Number(value))) throw new Error(`${name} 不是有效数字`);
  return Number(value);
}
function integer(value: unknown, name: string, fallback?: number): number {
  if (value == null || value === "") {
    if (fallback !== undefined) return fallback;
  }
  const n = number(value, name);
  if (!Number.isSafeInteger(n) || n < 0 || n > 0xffffffff) throw new Error(`${name} 超出无符号整数范围`);
  return n;
}
function boolean(value: unknown, name: string): boolean {
  if (value === true || value === "true" || value === 1 || value === "1") return true;
  if (value == null || value === "" || value === false || value === "false" || value === 0 || value === "0") return false;
  throw new Error(`${name} 不是有效布尔值`);
}
function sample(row: Row): TelemetrySamplePoint {
  const result: TelemetrySamplePoint = {
    webSession: integer(row.webSession, "webSession", 0),
    streamSequence: integer(row.streamSequence, "streamSequence", 0),
    sampleSequence: integer(row.sampleSequence, "sampleSequence"),
    timestampMs: integer(row.timestampMs, "timestampMs"),
    receivedIsoTime: typeof row.receivedIsoTime === "string" ? row.receivedIsoTime : "",
    receivedChannelMask: integer(row.receivedChannelMask, "receivedChannelMask"),
    outputAllowed: boolean(row.outputAllowed, "outputAllowed"),
    realOutputEnabled: boolean(row.realOutputEnabled, "realOutputEnabled"),
    systemState: integer(row.systemState, "systemState", 0),
    droppedSincePrevious: boolean(row.droppedSincePrevious, "droppedSincePrevious"),
    activationEpochLow16: integer(row.activationEpochLow16, "activationEpochLow16", 0),
    leftPositionDeg: null, rightPositionDeg: null, leftVelocityDegS: null, rightVelocityDegS: null,
    leftMotorTorqueNm: null, rightMotorTorqueNm: null, leftPhasePercent: null, rightPhasePercent: null,
    leftConfidencePercent: null, rightConfidencePercent: null, leftAssistSuggestionNm: null,
    rightAssistSuggestionNm: null, leftAppliedTorqueNm: null, rightAppliedTorqueNm: null,
  };
  for(const key of ['resetSummary','afoSummary'] as const) {
    const maskKey=key==='resetSummary'?'resetSummaryConflictMask':'afoSummaryConflictMask';
    const mask=integer(row[maskKey],maskKey,0);if(mask>3)throw new Error('优先摘要冲突位无效');
    if(row[maskKey]!==undefined)result[maskKey]=mask;
    if(row[key]!=null&&row[key]!=='') {
      const pair=typeof row[key]==='string'?JSON.parse(row[key]):row[key];
      validatePriorityPair(pair,key==='resetSummary'?'reset':'afo');
      const clean=[...pair] as ResetPair|AfoSummaryPair;
      for(let i=0;i<2;i++)if(mask&(1<<i))clean[i]=null;
      if(key==='resetSummary') {
        result.resetSummary=clean as ResetPair;
        for(const d of result.resetSummary)if(d&&(d.flags&64)&&((result.timestampMs-d.resetMs)>>>0)>=0x80000000)throw new Error('复位时间晚于采样帧');
      } else {
        result.afoSummary=clean as AfoSummaryPair;
        for(const d of result.afoSummary)if(d&&d.outputMs!==result.timestampMs)throw new Error('AFO 摘要时间与采样帧不一致');
      }
    }
  }
  if(row.imuReadings!=null&&row.imuReadings!=='') {
    const readings=typeof row.imuReadings==='string'?JSON.parse(row.imuReadings):row.imuReadings;
    validateBleImuReadings(readings);result.imuReadings=readings;
  }
  if(row.phaseDynamicsConflictMask!==undefined&&row.phaseDynamicsConflictMask!=='') {
    const mask=Number(row.phaseDynamicsConflictMask);
    if(!Number.isInteger(mask)||mask<0||mask>3)throw new Error('动态状态冲突标志无效');
    result.phaseDynamicsConflictMask=mask;
  }
  if(row.phaseDynamics!=null&&row.phaseDynamics!=='') {
    const pair=typeof row.phaseDynamics==='string'?JSON.parse(row.phaseDynamics):row.phaseDynamics;
    validatePhaseDynamicsPair(pair);result.phaseDynamics=[...pair];
    for(let i=0;i<2;i++)if((result.phaseDynamicsConflictMask??0)&(1<<i))result.phaseDynamics[i]=null;
  }
  if(row.phaseCoreConflict!==undefined&&row.phaseCoreConflict!=='')result.phaseCoreConflict=boolean(row.phaseCoreConflict,'phaseCoreConflict');
  if(row.phaseCore!=null&&row.phaseCore!=='') {
    const core=typeof row.phaseCore==='string'?JSON.parse(row.phaseCore):row.phaseCore;
    validatePhaseCore(core);result.phaseCore=core;
  }
  if(result.phaseCoreConflict)result.phaseCore=null;
  if(row.phaseTraceExpected!==undefined)result.phaseTraceExpected=boolean(row.phaseTraceExpected,"phaseTraceExpected");
  if(row.phaseTraceConflictMask!==undefined) {
    result.phaseTraceConflictMask=integer(row.phaseTraceConflictMask,"phaseTraceConflictMask",0);
    if(result.phaseTraceConflictMask>3)throw new Error("相位追溯冲突位无效");
  }
  if(row.phaseTraceWords!=null&&row.phaseTraceWords!=="") {
    const words=typeof row.phaseTraceWords==="string"?JSON.parse(row.phaseTraceWords):row.phaseTraceWords;
    validatePhaseTracePair(words);result.phaseTraceWords=[...words];result.phaseTraceExpected=true;
    for(let i=0;i<2;i++)if((result.phaseTraceConflictMask??0)&(1<<i))result.phaseTraceWords[i]=null;
  }
  if(row.afoAuxExpected!==undefined&&row.afoAuxExpected!=='')result.afoAuxExpected=boolean(row.afoAuxExpected,'afoAuxExpected');
  if(row.afoAuxConflictMask!==undefined&&row.afoAuxConflictMask!=='') {
    result.afoAuxConflictMask=integer(row.afoAuxConflictMask,'afoAuxConflictMask',0);
    if(result.afoAuxConflictMask>3)throw new Error('AFO 冲突位无效');
  }
  if(row.afoAuxWords!=null&&row.afoAuxWords!=='') {
    const pair=typeof row.afoAuxWords==='string'?JSON.parse(row.afoAuxWords):row.afoAuxWords;
    validateAfoAuxPair(pair);result.afoAuxWords=[...pair];result.afoAuxExpected=true;
    for(let i=0;i<2;i++)if((result.afoAuxConflictMask??0)&(1<<i))result.afoAuxWords[i]=null;
    validateAfoAuxFrame(result.afoAuxWords,result.timestampMs,result.phaseTraceWords);
  }
  if(row.healthExpected!==undefined)result.healthExpected=boolean(row.healthExpected,"healthExpected");
  if(row.controlHealthWords!=null&&row.controlHealthWords!=="") {
    const words=typeof row.controlHealthWords==="string"?JSON.parse(row.controlHealthWords):row.controlHealthWords;
    validateHealthWords(words);result.controlHealthWords=words;result.healthExpected=true;
  }
  if(row.diagnosticExpected!==undefined)result.diagnosticExpected=boolean(row.diagnosticExpected,"diagnosticExpected");
  if(row.assistDiagnosticWords!=null&&row.assistDiagnosticWords!=="") {
    const words=typeof row.assistDiagnosticWords==="string"?JSON.parse(row.assistDiagnosticWords):row.assistDiagnosticWords;
    validateDiagnosticWords(words);result.assistDiagnosticWords=words;result.diagnosticExpected=true;
  }
  if (result.receivedChannelMask > 511) throw new Error("记录包含不支持的遥测通道");
  for (const channel of SCOPE_CHANNELS.filter(c=>!c.traceKind)) for (const field of [channel.left, channel.right]) {
    const value = row[field];
    if(channel.bit>=128&&!(result.receivedChannelMask&channel.bit)&&(value==null||value===""))continue;
    const parsed = value == null || value === "" ? null : number(value, field);
    // An uncollected channel must never acquire a fabricated zero/value.
    result[field] = (result.receivedChannelMask & channel.bit) ? parsed : null;
  }
  return result;
}

/** RFC-style CSV cells: BOM, CRLF, escaped quotes and quoted line breaks. */
function csvRows(text: string): string[][] {
  const rows: string[][] = []; let row: string[] = [], cell = "", quoted = false, closed = false;
  const finishCell = () => { row.push(cell); cell = ""; closed = false; };
  const finishRow = () => {
    finishCell(); if (row.some(value => value !== "")) rows.push(row); row = [];
    if (rows.length > MAX_ROWS) throw new Error("文件行数超过回放上限");
  };
  for (let i = 0; i < text.length; i++) {
    const c = text[i];
    if (quoted) {
      if (c === '"') {
        if (text[i + 1] === '"') { cell += '"'; i++; }
        else { quoted = false; closed = true; }
      } else cell += c;
    } else if (c === ",") finishCell();
    else if (c === "\n" || c === "\r") { finishRow(); if (c === "\r" && text[i + 1] === "\n") i++; }
    else if (c === '"' && !cell && !closed) quoted = true;
    else { if (closed || c === '"') throw new Error("CSV 引号格式错误"); cell += c; }
  }
  if (quoted) throw new Error("CSV 引号未闭合，文件可能不完整");
  if (cell || row.length || closed) finishRow();
  return rows;
}

export function buildRecordingPlayback(name: string, rows: readonly unknown[], events: readonly RecordingEvent[] = [], diagnosticCount = 0, context?:unknown): RecordingPlayback {
  if (!rows.length) throw new Error("没有可回放的蓝牙遥测样本；本回放需要包含蓝牙遥测样本的 CSV / JSONL");
  if (rows.length > MAX_SAMPLES) throw new Error("记录超过 72000 个时刻，请分段导出后回放");
  const segments: PlaybackSegment[] = [];
  let current: PlaybackSegment | undefined;
  let duplicateCount = 0;
  rows.forEach((row, index) => {
    let point: TelemetrySamplePoint;
    try { if (!object(row)) throw new Error("样本必须为对象"); point = sample(row); }
    catch (error) { throw new Error(`第 ${index + 1} 个采样：${(error as Error).message}`); }
    const previous = current?.samples.at(-1);
    const dt = previous ? (point.timestampMs - previous.timestampMs) >>> 0 : 0;
    const seq = previous ? (point.sampleSequence - previous.sampleSequence) >>> 0 : 0;
    const sameStream = previous && previous.webSession === point.webSession && previous.streamSequence === point.streamSequence;
    if (sameStream && dt === 0 && seq === 0) {
      // Multi-channel snapshots may be repeated in older exports.
      const merged = { ...previous, ...point, receivedChannelMask: previous.receivedChannelMask | point.receivedChannelMask,
        droppedSincePrevious: previous.droppedSincePrevious || point.droppedSincePrevious };
      for (const c of SCOPE_CHANNELS.filter(c=>!c.traceKind)) if (!(point.receivedChannelMask & c.bit)) {
        if(c.bit>=128&&previous[c.left]===undefined&&previous[c.right]===undefined)continue;
        merged[c.left] = previous[c.left]??null; merged[c.right] = previous[c.right]??null;
      }
      current!.samples[current!.samples.length - 1] = merged; duplicateCount++; return;
    }
    if (!current || !sameStream || dt >= 0x80000000 || seq >= 0x80000000 || seq === 0) {
      current = { samples: [], times: [], duration: 0, rateHz: 10, channelMask: 0, markers: [] };
      segments.push(current);
    }
    // Accumulate integer device milliseconds, avoiding a 10 s ending at 9.999…
    // that browser range controls round down by one step.
    const time = current.samples.length ? (Math.round(current.times.at(-1)! * 1000) + dt) / 1000 : 0;
    current.samples.push(point); current.times.push(time); current.duration = time;
  });
  for (const segment of segments) {
    const intervals: number[] = [];
    segment.samples.forEach((p, i) => {
      segment.channelMask |= p.receivedChannelMask;
      if (i && ((p.sampleSequence - segment.samples[i-1].sampleSequence) >>> 0) === 1) {
        const dt = segment.times[i] - segment.times[i-1]; if (dt > 0 && dt < 2) intervals.push(dt);
      }
    });
    intervals.sort((a, b) => a - b);
    if (intervals.length) segment.rateHz = 1 / intervals[Math.floor(intervals.length / 2)];
    const host = segment.samples.map(p => Date.parse(p.receivedIsoTime));
    const monotonic = host.every((t, i) => Number.isFinite(t) && (!i || t >= host[i-1]));
    if (monotonic) for (const event of events) {
      if (event.type !== "wearer_motion_marker" || !object(event.value)) continue;
      const t = Date.parse(event.hostTime);
      if (!Number.isFinite(t) || t < host[0] || t > host.at(-1)!) continue;
      const index = upperBound(host, t) - 1;
      segment.markers.push({ seconds: segment.times[index], hostTime: event.hostTime,
        label: event.value.state === "moving" ? "开始抬腿/行走" : event.value.state === "legs_still" ? "双腿已停住" : "动作标记" });
    }
  }
  const warnings = [];
  if (diagnosticCount) warnings.push(`文件含 ${diagnosticCount} 条 USB 诊断；本示波器仅回放蓝牙遥测，不混合两种采样时间轴。`);
  if (duplicateCount) warnings.push(`已合并 ${duplicateCount} 个同一时刻的通道更新。`);
  if (segments.length > 1) warnings.push("记录包含会话、遥测流切换或时间/序号回退，请选择分段查看；不会跨段连线。");
  return { phaseOrigin:gaitOriginForContext(context), name, segments, sampleCount: segments.reduce((n, s) => n + s.samples.length, 0), diagnosticCount, warnings };
}

export function parseRecordingPlayback(text: string, name: string): RecordingPlayback {
  if (new TextEncoder().encode(text).byteLength > MAX_PLAYBACK_BYTES) throw new Error("文件超过 64 MB，请分段导出");
  text = text.replace(/^\ufeff/, "").trim();
  if (!text) throw new Error("文件为空");
  if (text.startsWith("{")) {
    let bundle: unknown;
    try { bundle = JSON.parse(text); } catch { /* Multi-line JSONL is parsed below. */ }
    if (object(bundle) && "record" in bundle && "points" in bundle) {
      const validated = validateGaitBundle(bundle);
      return buildGaitPlayback(validated.record, validated.points);
    }
  }
  let phaseOrigin=0;
  let rows: unknown[] = [], events: RecordingEvent[] = [], diagnostics = 0;
  if (text.startsWith("{")) {
    const lines = text.split(/\r?\n/); let sessions = 0;
    if (lines.length > MAX_ROWS) throw new Error("文件行数超过回放上限");
    lines.forEach((line, i) => {
      if (!line.trim()) return;
      let row: unknown;
      try { row = JSON.parse(line); } catch { throw new Error(`JSONL 第 ${i + 1} 行无法解析，请检查文件是否完整`); }
      if (!object(row)) throw new Error(`JSONL 第 ${i + 1} 行不是对象`);
      if (row.type === "session") {
        if (++sessions > 1) throw new Error("文件包含多个记录头，请分别导入原始文件");
        if (row.schema !== 1 && row.schema !== 2) throw new Error("不支持此记录版本，请使用原始 CSV 或版本 1/2 的 JSONL");
        if(object(row.context))phaseOrigin=gaitOriginForContext(row.context);
        if (Array.isArray(row.events)) events = row.events.filter((e): e is RecordingEvent =>
          object(e) && typeof e.hostTime === "string" && typeof e.type === "string");
      } else if (row.type === "sample" || row.type == null) rows.push(row);
      else if (typeof row.type === "string" && /^usb_(trace|first_fault|counters|system|identity|config|gap|error)$/.test(row.type)) diagnostics++;
      else throw new Error(`JSONL 第 ${i + 1} 行包含不支持的记录类型`);
    });
  } else {
    const parsed = csvRows(text), header = parsed.shift();
    if (!header || !["timestampMs", "sampleSequence", "receivedChannelMask"].every(key => header.includes(key)))
      throw new Error("这不是遥测 CSV，请导入“下载 CSV”或“导出遥测 CSV”的文件；本回放暂不支持仅含 USB 诊断的 CSV");
    if (new Set(header).size !== header.length) throw new Error("CSV 存在重复列名");
    rows = parsed.map((cells, i) => {
      if (cells.length !== header.length) throw new Error(`CSV 第 ${i + 2} 行列数不匹配`);
      return Object.fromEntries(header.map((key, n) => [key, cells[n]]));
    });
  }
  if(!text.startsWith("{")) {
    const versions=[...new Set(rows.map(r=>object(r)?r.firmware:undefined))];
    if(versions.length===1)phaseOrigin=gaitOriginForFirmware(versions[0]);
    const origins=[...new Set(rows.map(r=>object(r)?r.phaseOrigin:undefined))];
    if(origins.length===1 && typeof origins[0]==="string" && /^[0-3]$/.test(origins[0]))
      phaseOrigin=Number(origins[0]);
  }
  return {...buildRecordingPlayback(name, rows, events, diagnostics),phaseOrigin};
}

function upperBound(times: readonly number[], value: number): number {
  let lo = 0, hi = times.length;
  while (lo < hi) { const mid = (lo + hi) >>> 1; if (times[mid] <= value) lo = mid + 1; else hi = mid; }
  return lo;
}
export function playbackWindow(segment: PlaybackSegment, seconds: number, windowSeconds: number): ScopePoint[] {
  const end = upperBound(segment.times, seconds);
  const start = upperBound(segment.times, seconds - windowSeconds - 1e-9);
  return segment.samples.slice(start, end).map((sample, i) => ({ sample, seconds: segment.times[start + i] - seconds }));
}
export function playbackStep(segment: PlaybackSegment, seconds: number, direction: -1 | 1): number {
  const index = direction === 1 ? upperBound(segment.times, seconds + 1e-9) : upperBound(segment.times, seconds - 1e-9) - 1;
  return segment.times[Math.max(0, Math.min(segment.times.length - 1, index))];
}
