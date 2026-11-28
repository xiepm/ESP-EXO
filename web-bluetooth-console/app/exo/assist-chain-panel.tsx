'use client';
import {chainReasons,motionStateNames,type AssistChain} from '@/lib/exo-assist-chain';
const percent=(v:number|null)=>v===null?'—':`${(v*100).toFixed(1)}%`;
const torque=(v:number|null)=>v===null?'—':`${v.toFixed(3)} N·m`;
export function AssistChainPanel({snapshots,available,busy,onRead,auto,onAuto}:{snapshots:(AssistChain|null)[];available:boolean;busy:boolean;onRead:()=>void;auto:boolean;onAuto:(v:boolean)=>void}) {
  return <article className="exo-card exo-assist-chain" aria-label="助力计算链路">
    <div className="exo-card-heading"><div><p className="exo-kicker">助力计算链路</p><h2>数据 → 运动状态与相位 → 助力输出</h2></div>
      <button className="exo-button secondary" disabled={!available||busy} onClick={onRead}>读取链路快照</button></div>
    <p>每侧各级数值来自同一个主控周期；左右侧可能读取于不同时刻。快照不随波形自动更新。读取不会启动助力。</p>
    <p>自 0.11.35 起，相位置信度仅供观察，不参与助力大小或开关；计算时相位增益为 100%。实际相位失效仍暂停助力。</p>
    <label className="exo-confirm-row"><input type="checkbox" checked={auto} disabled={!available} onChange={e=>onAuto(e.target.checked)}/>每5秒更新链路诊断，并随行走记录保存</label>
    {!available&&<p>连接支持链路诊断的固件后可读取分项诊断；旧记录保留原质量含义。</p>}
    <div className="exo-joint-grid">{snapshots.map((c,i)=><section key={i} className="exo-card exo-chain-side">
      <h3>{i===0?'左腿':'右腿'}</h3>{!c?<p>尚未读取</p>:<>
        <p>快照主控时间 {(c.deviceTimeMs/1000).toFixed(3)} s · 接收 {new Date(c.readHostTime).toLocaleTimeString()} · 周期序号 {c.sequence}</p>
        <div className="exo-data-grid">
          <div><span>数据有效性</span><b>{c.flags&1?'有效':'无效'} / {c.sourceAgeMs===65535?'未知或≥65535':c.sourceAgeMs} ms</b></div>
          <div><span>运动状态</span><b>{motionStateNames[c.motionState]}</b></div>
          <div><span>相位质量（非准确率）</span><b>{percent(c.phaseQuality)}</b></div>
          <div><span>预测质量 / 等待质量</span><b>{percent(c.predictionQuality)} / {percent(c.waitingQuality)}</b></div>
          <div><span>平滑周期预测误差</span><b>{percent(c.predictionError)}</b></div>
          <div><span>预测周期 / 事件年龄</span><b>{c.periodMs} / {c.eventAgeMs} ms</b></div>
          <div><span>启动增益</span><b>{percent(c.startupGain)}</b></div>
          <div><span>相位增益 / 运动增益</span><b>{percent(c.phaseGain)} / {percent(c.motionGain)}</b></div>
          <div><span>三级增益乘积（限幅前）</span><b>{percent(c.totalGain)}</b></div>
        </div>
        <ol className="exo-chain-stages">{[
          ['配置曲线（含内部强度）',c.rawNm],['启动渐入后',c.startupNm],['相位增益后',c.qualityNm],['运动增益后',c.motionNm],['方向检查后',c.directionNm],['力矩 / 功率 / 变化率限制后',c.limitedNm],['外层上限与单侧等级后建议',c.suggestionNm],['最终发送的助力增量',c.appliedNm],
        ].map(([label,value])=><li key={String(label)}><span>{label}</span><b>{torque(value as number|null)}</b></li>)}</ol>
        <p>限制原因：{chainReasons(c).join('；')}。</p>
        <details><summary>最终命令与计算说明</summary><p>最终前馈命令：{torque(c.finalNm)}，包含基础控制项；不是实测人体力矩。助力增量只表示已确认发送的命令。</p><p>三级增益乘积不包含换参过渡、启动限幅、外层等级或最终输出门；以逐级力矩为准。未启动或门关闭时，未执行的计算级显示零。</p></details>
      </>}</section>)}</div>
  </article>;
}
