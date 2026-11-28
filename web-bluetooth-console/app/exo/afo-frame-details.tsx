"use client";
import {decodeAfoAux,AFO_STATES,AFO_ORIGINS,AFO_MAPPING,AFO_REASONS} from '@/lib/exo-afo-auxiliary';
import {maskNames} from '@/lib/exo-phase-trace';
import type {TelemetrySamplePoint} from '@/lib/exo-telemetry-stream';
const n=(x:number|null)=>x===null?'—':x.toFixed(4);
export default function AfoFrameDetails({sample}:{sample:TelemetrySamplePoint}) {
 if(!sample.afoAuxExpected)return <p>此帧未记录辅助 AFO。</p>;
 return <section aria-label="辅助 AFO 逐帧追溯" style={{gridColumn:'1 / -1',minWidth:0}}><h4>辅助 AFO · 独立动态参考</h4>
 <p>与 A、B 共用编码器和事件，不是独立置信票。事件对齐尚未验证为 A 时间相位映射；不替代最终参考或助力许可。摘要按 AFO 已积分样本年龄绘制（4 ms 向上量化），完整明细保留精确源时间。</p>
 {(['左','右'] as const).map((side,i)=>{
  const compact=sample.afoSummary?.[i];
  const summary=(sample.afoSummaryConflictMask??0)&(1<<i)?<p>{side}侧 AFO 摘要冲突。</p>:compact?<p>{side}侧 AFO 摘要：{AFO_STATES[compact.state]}；参考 {compact.referencePercent??'—'} %（同侧屈髋峰事件原点）；频率 {compact.frequencyHz??'—'} Hz；样本年龄 {compact.sampleAgeMs===null?'未知或 ≥1020':compact.sampleAgeMs} ms；源数据{compact.flags&2?'有效':'无效'}、{compact.flags&4?'新鲜':'过期'}。</p>:null;
  const w=sample.afoAuxWords?.[i];
  if(!w||((sample.afoAuxConflictMask??0)&(1<<i)))return <div key={side}>{summary}<p>{side}侧 AFO 明细：{(sample.afoAuxConflictMask??0)&(1<<i)?'分包冲突':'分包缺失 / 尚未收齐'}；摘要与明细独立记录。</p></div>;
  const d=decodeAfoAux(w),flag=(mask:number)=>d.flags&mask?'是':'否';
  const rows=[['状态',`${AFO_STATES[d.state]}；有效 ${flag(16)}；源数据有效 ${flag(2)}；新鲜 ${flag(4)}；新样本 ${flag(64)}`],
   ['控制帧 / 坐标代次',`${d.controlSequence} / ${d.coordinateEpoch}`],
   ['源代次 / 位置代次 / 样本计数',`${d.sourceEpoch} / ${d.positionEpoch} / ${d.sourceCount}`],
   ['源 / 已积分样本 / 输出时间 μs',`${d.sourceUs} / ${d.sampleUs} / ${d.outputUs}；源年龄 ${d.sourceAgeUs} μs`],
   ['振荡相位 / 原点',`${n(d.oscillatorPhase)} 圈 / ${AFO_ORIGINS[d.oscillatorOrigin]}`],
   ['AFO 参考相位 / 原点',`${n(d.referencePhase)} 圈（有效 ${flag(32)}） / ${AFO_ORIGINS[d.referenceOrigin]}`],
   ['频率 / 变化率 / 源时间间隔',`${n(d.frequencyHz)} Hz / ${d.flags&128?n(d.frequencyRateHzS):'—'} Hz/s / ${n(d.dtS)} s`],
   ['重建 / 残差 / RMS',`${n(d.reconstructedDeg)} / ${n(d.residualDeg)} / ${n(d.residualRmsDeg)} °`],
   ['残差窗口',`${d.residualStartUs}–${d.residualEndUs} μs；EMA τ=${n(d.residualTauS)} s，支持时长 ${n(d.residualSupportS)} s`],
   ['获取代次 / 初始化时间',`${d.generation} / ${d.initializedUs} μs；本样本初始化 ${flag(256)}`],
   ['事件对齐来源',`${AFO_MAPPING[d.mappingReason]}；同侧事件 #${d.eventId}，代次 ${d.eventEpoch}，te=${d.eventUs} / tc=${d.confirmationUs} μs`],
   ['映射偏移 / 验证',`${n(d.offsetCycle)} 圈；时间映射已验证 ${flag(1024)}；事件初始化振荡器 ${flag(2048)}；事件校正振荡器 ${flag(4096)}`],
   ['原因 / 最近复位原因',`${maskNames(d.reasons,AFO_REASONS)} / ${maskNames(d.resetReason,AFO_REASONS)}`],
   ['采样窗口',`${d.windowStartSequence}–${d.controlSequence}，${d.windowTicks} 控制周期，${d.invalidTicks} 无效，${d.newSamples} 新源样本，${d.mappingUpdates} 次映射更新；${maskNames(d.windowFlags,['无效','初始化','映射更新','停止','控制序号或代次缺口'])}`],
   ['运行开销 / 证据掩码',`${d.executionUs} μs，历史最大 ${d.maximumExecutionUs} μs；0x${d.evidenceMask.toString(16)}`],
   ['谐波系数 cos / sin',`${d.cosineDeg.map(n).join(', ')} / ${d.sineDeg.map(n).join(', ')} °`]];
  return <section key={side} className="exo-phase-frame-side" style={{marginTop:12}}><h4>{side}侧 AFO</h4>{summary}<dl style={{fontSize:12,lineHeight:1.7,margin:0}}>{rows.map(([a,b])=><div key={a} style={{marginBottom:12}}><dt style={{fontWeight:600,color:'#537182'}}>{a}</dt><dd style={{margin:0,fontVariantNumeric:'tabular-nums'}}>{b}</dd></div>)}</dl></section>;
 })}</section>;
}
