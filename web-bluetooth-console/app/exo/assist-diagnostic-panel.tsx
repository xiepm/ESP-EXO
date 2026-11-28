'use client';
import ControlHealthPanel from './control-health-panel';
import {useMemo,useState} from 'react';
import type {TelemetrySamplePoint} from '@/lib/exo-telemetry-stream';
import {decodeDiagnosticWords,DIAGNOSTIC_STAGE_NAMES,ZERO_REASONS} from '@/lib/exo-assist-diagnostic';
import {motionStateNames} from '@/lib/exo-assist-chain';
const percent=(v:number|null)=>v===null?'—':`${(v*100).toFixed(1)}%`;
const nm=(v:number|null)=>v===null?'未确认':`${v.toFixed(3)} N·m`;
const key=(s:TelemetrySamplePoint)=>`${s.webSession}:${s.streamSequence}:${s.sampleSequence}`;
export default function AssistDiagnosticPanel({samples,windowSeconds=10,replay=false}:{samples:readonly TelemetrySamplePoint[];windowSeconds?:number;replay?:boolean}) {
  const [selected,setSelected]=useState<string|null>(null);
  const view=useMemo(()=>{
    const last=samples.at(-1);if(!last)return {expected:[],complete:[],totals:[Array(16).fill(0),Array(16).fill(0)]} as {expected:TelemetrySamplePoint[];complete:TelemetrySamplePoint[];totals:number[][]};
    const recent=samples.filter(s=>s.webSession===last.webSession&&s.streamSequence===last.streamSequence&&((last.timestampMs-s.timestampMs)>>>0)<=windowSeconds*1000);
    const expected=recent.filter(s=>s.diagnosticExpected),complete=expected.filter(s=>s.assistDiagnosticWords);
    const totals=[Array(16).fill(0),Array(16).fill(0)] as number[][];
    for(const s of complete)for(let i=0;i<2;i++){
      const d=decodeDiagnosticWords(s.assistDiagnosticWords![i]);
      if(d.applicable&&!d.saturated)d.counts.forEach((v,j)=>totals[i][j]+=v);
    }
    return {expected,complete,totals};
  },[samples,windowSeconds]);
  const current=view.complete.find(s=>key(s)===selected)??view.complete.at(-1);
  return <article className="exo-card exo-assist-diagnostic" aria-label="助力成因分析">
    <p className="exo-kicker">助力成因分析 · {replay?'历史记录':'实时记录'}</p>
    <h2>为什么助力变小或变为零</h2>
    <ControlHealthPanel samples={samples}/>
    <p>每秒5组诊断与对应波形采样对齐；两次上传之间，每个已执行控制周期都计入原因统计。数值是控制命令，不是人体实测助力。</p>
    <p>最近 {windowSeconds} 秒：完整诊断 {view.complete.length} / 应有 {view.expected.length} 组。待齐或缺失 {view.expected.length-view.complete.length} 组；未收到的诊断不补零、不沿用旧值。</p>
    <p>“应有”按已收到的波形标记统计；波形整组丢失时无法据此补算诊断。下方占比仅代表完整诊断覆盖的控制周期，不代表缺失期间。</p>
    {!view.expected.length&&<p>此窗口没有同步诊断。0.11.31连接后，在“采样与通道设置”开启“记录助力成因”，再开始遥测和记录；旧记录无法补算实际输出条件。</p>}
    {view.complete.length>0&&<>
      <div className="exo-diag-navigation"><label>检查采样时刻 <select aria-label="诊断采样时刻" value={view.complete.some(s=>key(s)===selected)?selected!:''} onChange={e=>setSelected(e.target.value||null)}>
        <option value="">跟随最近完整诊断</option>
        {view.complete.map(s=><option key={key(s)} value={key(s)}>{(s.timestampMs/1000).toFixed(3)} s · 样本 {s.sampleSequence}</option>)}
      </select></label><span>下方时刻与波形使用相同主控时间。</span></div>
      <div className="exo-diag-timeline" aria-label="零助力原因时间线">{view.complete.map(s=>{
        const d=s.assistDiagnosticWords!.map(decodeDiagnosticWords),zero=d.some(x=>x.primary!==0);
        return <button key={key(s)} type="button" className={zero?'limited':'nonzero'} aria-pressed={current&&key(current)===key(s)}
          title={`${(s.timestampMs/1000).toFixed(3)} s · 左：${ZERO_REASONS[d[0].primary]} · 右：${ZERO_REASONS[d[1].primary]}`} onClick={()=>setSelected(key(s))}/>;
      })}</div>
      <p>时间线：蓝色表示两侧采样时刻均确认有非零助力；橙色表示至少一侧为零或未确认发送。点击查看该时刻。</p>
    </>}
    {current&&<><p>当前检查：主控 {(current.timestampMs/1000).toFixed(3)} s · 遥测序号 {current.sampleSequence}</p>
      <div className="exo-joint-grid">{current.assistDiagnosticWords!.map((w,i)=>{
        const d=decodeDiagnosticWords(w),counts=view.totals[i],total=counts.reduce((a,b)=>a+b,0);
        const top=counts.map((n,j)=>({n,j})).filter(x=>x.n&&x.j).sort((a,b)=>b.n-a.n);
        const motion=d.amplitudeGain===null||d.speedGain===null?null:d.amplitudeGain*d.speedGain;
        return <section className="exo-card exo-chain-side" key={i}>
          <h3>{i===0?'左腿':'右腿'} · {d.applicable?ZERO_REASONS[d.primary]:'当前策略不适用'}</h3>
          {d.levelPercent===0&&<p className="exo-diag-alert">本侧等级为0%，配置主动关闭附加助力。</p>}
          <p>已覆盖周期内无确认非零输出：{total?percent(1-counts[0]/total):'—'} · 已统计 {total} 个控制周期</p>
          <p>主要原因：{top.slice(0,3).map(x=>`${ZERO_REASONS[x.j]} ${x.n}次`).join('；')||'未记录阻断'}。多项同时成立时按约定优先级计数。</p>
          {d.saturated&&<p>此快照计数溢出，已从占比统计中排除。</p>}
          <div className="exo-data-grid">
            <div><span>数据 / 源年龄</span><b>{d.flags&1?'有效':'无效'} / {d.sourceAgeMs??'未知'} ms</b></div>
            <div><span>运动 / 相位</span><b>{motionStateNames[d.motionState]} / {d.flags&2?'有效':'不适用'}</b></div>
            <div><span>预测质量 / 等待质量</span><b>{percent(d.predictionGain)} / {percent(d.waitingGain)}</b></div>
            <div><span>周期误差 / 周期</span><b>{percent(d.predictionError)} / {d.periodMs??'—'} ms</b></div>
            <div><span>启动增益 / 相位增益</span><b>{percent(d.startupGain)} / {percent(d.phaseGain)}</b></div>
            <div><span>幅度增益 / 速度增益</span><b>{percent(d.amplitudeGain)} / {percent(d.speedGain)}</b></div>
            <div><span>运动增益 / 单侧等级</span><b>{percent(motion)} / {d.levelPercent}%</b></div>
            <div><span>方向 / 输出 / 发送</span><b>{d.flags&16?'通过':'未通过'} / {d.flags&64?'允许':'关闭'} / {d.flags&32?'已确认':'未确认'}</b></div>
          </div>
          <ol className="exo-chain-stages">{DIAGNOSTIC_STAGE_NAMES.map((name,j)=><li key={name}><span>{name}</span><b>{nm(d.stages[j])}</b></li>)}</ol>
          <details><summary>输入证据与全部阻断条件</summary>
            <p>摆幅 {d.amplitude??'—'}°，参考幅度 {d.referenceAmplitude??'—'}°，采用速度 {d.speed??'—'}°/s；事件年龄 {d.eventAgeMs??'—'} ms。</p>
            <p>控制序号 {d.controlSequence}，配置代次 {d.generation}；故障位 {d.faults}，锁定原因 {d.lockReasons}，输出拒绝码 {d.rejectReason}。</p>
            <p>{ZERO_REASONS.filter((_,j)=>j>0&&(d.reasons&(1<<j))).join('；')||'没有记录阻断条件'}。</p>
            <p>增益与质量量化精度0.5个百分点，力矩精度0.001 N·m。未执行的计算级为零；未确认发送显示“未确认”。发送确认仅表示主控提交成功，不代表电机已经执行。计数基于量化分辨率，包含小于0.0005 N·m的输出。</p>
          </details>
        </section>;
      })}</div></>}
  </article>;
}
