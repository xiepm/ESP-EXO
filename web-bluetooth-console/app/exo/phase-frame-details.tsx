"use client";
import AfoFrameDetails from './afo-frame-details';
import {EVIDENCE_MODES} from "@/lib/exo-phase-dynamics";
import {decodePhaseTrace,ESTIMATOR_STATES,MOTION_STATES,PHASE_GATE_REASONS,PHASE_UPDATES,INPUT_REJECTIONS,ESTIMATOR_REJECTIONS,OBSERVATION_REJECTIONS,EVENT_REJECTIONS,maskNames} from '@/lib/exo-phase-trace';
import {DIAGNOSTIC_STAGE_NAMES,ZERO_REASONS} from '@/lib/exo-assist-diagnostic';
import type {TelemetrySamplePoint} from '@/lib/exo-telemetry-stream';
const value=(n:number|null|undefined,d=4)=>n==null?'—':n.toFixed(d);
export default function PhaseFrameDetails({sample}:{sample:TelemetrySamplePoint|null}) {
 if(!sample)return <p>尚无采样帧。</p>;
 return <div className="exo-phase-frame" aria-label="相位与力矩逐帧追溯">
  <p>流 {sample.streamSequence} · 采样 {sample.sampleSequence} · 设备时间 {sample.timestampMs} ms{sample.droppedSincePrevious?' · 有传输缺口':''}</p>
  {sample.phaseDynamics?.map((d,i)=>d&&<p key={`dynamic-${i}`}>{i?'右':'左'}侧动态状态：{ESTIMATOR_STATES[d.state]} · {EVIDENCE_MODES[d.mode]}；频率 {value(d.frequencyHz,3)} Hz，变化率 {value(d.frequencyRateHzS,3)} Hz/s，不确定性指标 {value(d.uncertaintyPercent,1)} 个百分点；参考{d.referenceValid?'有效':'无效'}{d.cycleWait?'；窗口包含等待周期事件':''}{d.softTimeout?'；窗口包含事件超时':''}。</p>)}
  <section aria-label="锁存复位原因" style={{gridColumn:'1 / -1'}}>
   <h4>最近复位原因（优先摘要）</h4>
   {(['左','右'] as const).map((side,i)=>{
    const d=sample.resetSummary?.[i];
    if((sample.resetSummaryConflictMask??0)&(1<<i))return <p key={side}>{side}侧：复位摘要冲突。</p>;
    if(!d)return <p key={side}>{side}侧：摘要未收到或旧固件未提供，不能推断没有复位。</p>;
    if(!(d.flags&64))return <p key={side}>{side}侧：本遥测流开始以来未记录到复位。</p>;
    return <p key={side}>{side}侧：第 {d.count}{d.flags&128?'（计数已饱和）':''} 次复位段，起始设备时间 {d.resetMs} ms，距本帧 {((sample.timestampMs-d.resetMs)>>>0)/1000} 秒；估计器：{maskNames(d.estimatorReasons,ESTIMATOR_REJECTIONS)}；观测源：{maskNames(d.observationReasons,OBSERVATION_REJECTIONS)}；输入：{maskNames(d.flags&63,INPUT_REJECTIONS)}。这是锁存历史，恢复有效后仍保留。</p>;
   })}
  </section>
  <AfoFrameDetails sample={sample}/>
  {!sample.phaseTraceExpected?<p>这条记录没有同帧追溯数据，不能从曲线补推事件与状态。</p>:<>
   <p>时间单位为设备单调时钟 μs；事件及更新计数覆盖两次采样之间的控制周期。</p>
   {(['左','右'] as const).map((side,i)=>{
    const w=sample.phaseTraceWords?.[i];
    if(!w)return <p key={side}>{side}髋：{(sample.phaseTraceConflictMask??0)&(1<<i)?'追溯页冲突':'追溯页缺失 / 尚未收齐'}，不沿用其他帧。{sample.phaseCore&&!sample.phaseCoreConflict?'核心预测与许可已独立收到，见对应波形；详细事件和相图参数仍缺失。':''}</p>;
    const d=decodePhaseTrace(w),a=d.diagnostic;
    const phase=(n:number|null,valid:boolean)=>`${value(n===null?null:n*100,3)}%${valid?'':'（无效）'}`;
    return <section key={side} className="exo-phase-frame-side">
     <h4>{side}髋 · 控制帧 {d.controlSequence} · 坐标代次 {d.coordinateEpoch}</h4>
     <div style={{overflowX:'auto'}}><table><thead><tr><th>量</th><th>值</th><th>观测 / 输出时刻 μs</th></tr></thead><tbody>
      <tr><td>A 时间相位</td><td>{phase(d.timePhase,Boolean(d.flags&2))}</td><td>{d.timeObservedUs||'—'}</td></tr>
      <tr><td>B 几何相位{d.estimatorRejection&64?'（运动进度，未作时间相位融合）':''}</td><td>{phase(d.geometryPhase,Boolean(d.flags&4))}</td><td>{d.geometryObservedUs||'—'}{d.flags&256?'（滤波时间模型）':''}</td></tr>
      <tr><td>内部预测（非许可）</td><td>{value(d.phase===null?null:d.phase*100,3)}% · {value(d.frequencyHz)} Hz</td><td>{d.controlUs}</td></tr>
      <tr><td>最终有效参考</td><td>{d.flags&8?phase(d.phase,true):'—（无效）'}</td><td>{d.controlUs}</td></tr>
      <tr><td>相位层助力许可</td><td>{d.flags&512?'已旁路（测试）':d.flags&16?'允许':'禁止'}</td><td>{maskNames(d.inhibit,PHASE_GATE_REASONS)}</td></tr>
      <tr><td>输入反馈</td><td>计数 {d.sourceCount}</td><td>{d.sourceUs||'—'}</td></tr>
     </tbody></table></div>
     {d.dynamics&&<p>第二层证据：{EVIDENCE_MODES[d.dynamics.mode]}；频率离散度 {value(d.dynamics.frequencySpreadHz)} Hz；事件 / 几何残差 RMS {value(d.dynamics.eventResidualRms)} / {value(d.dynamics.geometryResidualRms)} 圈；残差年龄 {d.dynamics.eventResidualAgeUs===4294967295?'未知':d.dynamics.eventResidualAgeUs/1000} / {d.dynamics.geometryResidualAgeUs===4294967295?'未知':d.dynamics.geometryResidualAgeUs/1000} ms；预测距最近已用证据 {d.dynamics.predictionHorizonUs===4294967295?'未知':d.dynamics.predictionHorizonUs/1000} ms；最近锚点确认延迟 {d.dynamics.eventConfirmationDelayUs/1000} ms；待平滑修正 {value(d.dynamics.correctionDebt)} 圈。均不替代助力许可。</p>}
     {d.geometryDiagnostic&&<p>相图：{d.geometryDiagnostic.available?'本帧可用':'本帧不可用'}；x={value(d.geometryDiagnostic.x)}，y={value(d.geometryDiagnostic.y)}，半径={value(d.geometryDiagnostic.radius)}；中心={value(d.geometryDiagnostic.center)}°，半幅={value(d.geometryDiagnostic.amplitude)}°，速度中心={value(d.geometryDiagnostic.velocityCenter)}°/s，归一化周期={value(d.geometryDiagnostic.periodS)} s，代次事件 #{d.normalizationEventId}。回退={value(d.geometryDiagnostic.backwardCycle===null?null:d.geometryDiagnostic.backwardCycle*100,2)} 个百分点，持续 {d.geometryDiagnostic.backwardDurationUs/1000} ms；状态={['正常','短时局部回退','持续或大幅回退'][d.geometryDiagnostic.reversalState]}。窗口最大回退={value(d.geometryDiagnostic.windowMaxBackwardCycle===null?null:d.geometryDiagnostic.windowMaxBackwardCycle*100,2)} 个百分点 / {d.geometryDiagnostic.windowMaxBackwardDurationUs/1000} ms；窗口状态掩码 {d.geometryDiagnostic.windowReversalStates}。</p>}
     <p>估计：{ESTIMATOR_STATES[d.estimatorState]}；运动：{MOTION_STATES[d.motionState]}；相位许可：{d.flags&512?'已旁路（测试）':d.flags&16?'允许':'禁止'}（{maskNames(d.inhibit,PHASE_GATE_REASONS)}）。{d.flags&512?'内部估计直接作为最终参考；置信度仅供观察，START、输入检查及下游保护继续生效。':''}</p>
     <p>窗口 {d.windowStartSequence}–{d.controlSequence}，{d.windowTicks} 个控制周期：{maskNames(d.updates,PHASE_UPDATES)}；几何更新 {d.geometryUpdates} 次、锚定 {d.eventUpdates} 次、状态切换 {d.stateChanges} 次、复位 {d.resets} 次。</p>
     <p>{d.deltaValid?`展开相位变化：预测 ${value(d.predictionDelta)} 圈 + 净修正 ${value(d.correctionDelta)} 圈（含推进限速）。`:'窗口包含重捕获或缺口，相位增量不可连续比较。'} 锚点 #{d.anchorId}，时刻 {d.anchorUs||'—'}。</p>
     <p>拒绝原因：输入 {maskNames(d.inputRejection,INPUT_REJECTIONS)}；观测 {maskNames(d.observationRejection,OBSERVATION_REJECTIONS)}；估计 {maskNames(d.estimatorRejection,ESTIMATOR_REJECTIONS)}；窗口累计 {maskNames(d.windowRejections,ESTIMATOR_REJECTIONS)}。</p>
     {d.lostEvents>0&&<p role="status">事件缓存溢出：{d.lostEvents} 条未保存，本窗口事件不完整。</p>}
     {d.events.length?<div style={{overflowX:'auto'}}><table><thead><tr><th>事件</th><th>发生 te μs</th><th>确认 tc μs</th><th>结果</th></tr></thead><tbody>
      {d.events.map(e=><tr key={`${e.coordinateEpoch}:${e.id}`}><td>{e.kind===1?'屈髋峰':'伸髋峰'} #{e.id} · 控制帧 {e.controlSequence} / 代次 {e.coordinateEpoch}</td><td>{e.teUs}</td><td>{e.tcUs} · 延迟 {value((e.tcUs-e.teUs)/1000,1)} ms · 采样时间分辨率 {e.timingResolutionUs===null?'未知':`${e.timingResolutionSaturated?'≥':''}${e.timingResolutionUs/1000} ms`}</td><td>{e.accepted?'接受':'拒绝'} · {maskNames(e.rejection,EVENT_REJECTIONS)} · T={value(e.periodS)} s</td></tr>)}
     </tbody></table></div>:<p>本窗口无新事件{d.lostEvents?'（存在溢出）':''}。</p>}
     {a?<>
      {!a.applicable&&<p>本帧未使用自适应助力链，阶段值仅供诊断。</p>}
      <p>力矩原因：{maskNames(a.reasons,ZERO_REASONS)}；故障 0x{a.faults.toString(16)}，锁定原因 0x{a.lockReasons.toString(16)}，配置代次 {a.generation}。</p>
      <div style={{overflowX:'auto'}}><table><thead><tr><th>力矩处理阶段</th><th>N·m</th></tr></thead><tbody>{a.stages.map((n,k)=><tr key={k}><td>{DIAGNOSTIC_STAGE_NAMES[k]}</td><td>{value(n,3)}</td></tr>)}</tbody></table></div>
     </>:<p>本帧力矩诊断缺失，不能推断力矩变化原因。</p>}
    </section>;
   })}
  </>}
 </div>;
}
