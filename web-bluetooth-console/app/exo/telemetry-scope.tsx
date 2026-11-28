"use client";
import WaveformGrid from "./waveform-grid";
import BleImuScope from "./ble-imu-scope";
import PhaseFrameDetails from "./phase-frame-details";
import {decodePhaseTrace} from "@/lib/exo-phase-trace";
import { useMemo, useState } from "react";
import { IC_ESTIMATE_ORIGIN } from "@/lib/exo-gait-convention";
import type { TelemetrySamplePoint } from "@/lib/exo-telemetry-stream";
import { SCOPE_CHANNELS, SCOPE_PLOT, finiteScopeValue, scopeLatest, scopeNearest, scopePaths,
  scopeRange, internalPhaseStatus, scopeResetMarkers, scopeValue, scopeMissingReason, scopeWindow, scopeX, scopeY, type ScopePoint } from "@/lib/exo-scope";

export default function TelemetryScope({samples, windowSeconds, rateHz, channelMask, autoScale, showLeft, showRight,
  paused, reception, pointsOverride, phaseStreamStatus, phaseOrigin=0, clockLabel="主控时间"}: {samples: readonly TelemetrySamplePoint[];windowSeconds:number;rateHz:number;
  channelMask:number;autoScale:boolean;showLeft:boolean;showRight:boolean;paused:boolean;reception:string;pointsOverride?: readonly ScopePoint[];phaseStreamStatus?:"enabled"|"disabled"|"unsupported"|"unknown";phaseOrigin?:number;clockLabel?:string}) {
  const points=useMemo(()=>pointsOverride ?? scopeWindow(samples,windowSeconds),[samples,windowSeconds,pointsOverride]);
  const [traceOpen,setTraceOpen]=useState(false);
  const [selectedTrace,setSelectedTrace]=useState<TelemetrySamplePoint|null>(null);
  const refreshedTrace=selectedTrace?points.find(p=>p.sample.webSession===selectedTrace.webSession&&p.sample.streamSequence===selectedTrace.streamSequence&&p.sample.sampleSequence===selectedTrace.sampleSequence)?.sample??selectedTrace:null;
  const traceSample=reception==="replay"?points.at(-1)?.sample??null:refreshedTrace??points.at(-1)?.sample??null;
  const markers=useMemo(()=>points.flatMap(p=>(p.sample.phaseTraceWords??[]).flatMap((w,side)=>{
    if(!w)return [];const d=decodePhaseTrace(w);
    return d.events.map(e=>({side,event:e,seconds:p.seconds-(d.controlUs-e.teUs)/1e6}));
  })).filter(m=>m.seconds>=-windowSeconds&&m.seconds<=0),[points,windowSeconds]);
  const resets=useMemo(()=>scopeResetMarkers(points,windowSeconds),[points,windowSeconds]);
  const [cursor,setCursor]=useState<number|null>(null);
  const [expanded,setExpanded]=useState<number|null>(null);
  const format=(value:number|null|undefined)=>{const v=finiteScopeValue(value);return v===null?"—":v.toFixed(2);};
  const phaseOrder=(bit:number)=>bit===128?0:bit===256?1:bit===512?2:bit===8?3:bit===16384?4:bit===1024?5:bit===32?6:7;
  const observedPhases=reception!=="replay"||(channelMask&384)!==0;
  return <WaveformGrid storageKey="exo-waveforms-hip-v1" label={reception==="replay"?"左右髋记录回放示波器":"左右髋实时示波器"} items={[
    ...[...SCOPE_CHANNELS].sort((a,b)=>phaseOrder(a.bit)-phaseOrder(b.bit)).map(definition=>({
      id:`hip-${definition.bit}`,title:definition.title,
      available:definition.traceKind?points.some(p=>definition.traceKind?.startsWith('afo')?p.sample.afoAuxExpected:p.sample.phaseTraceExpected):definition.bit>=128?observedPhases:definition.bit!==4||(channelMask&4)!==0,
      render:()=>{
      const channel=definition;
      const selected=Boolean(channel.traceKind)||(channelMask&(channel.bit>=128?reception==="replay"?channel.bit:8:channel.bit))!==0;
      const range=scopeRange(points,channel,autoScale);
      const latest=scopeLatest(points,channel);
      const read=cursor===null?latest:scopeNearest(points,channel,cursor,rateHz);
      const pathsLeft=scopePaths(points,channel,"left",windowSeconds,range,rateHz,channel.traceKind==='prediction'?'confirmed':undefined);
      const pathsRight=scopePaths(points,channel,"right",windowSeconds,range,rateHz,channel.traceKind==='prediction'?'confirmed':undefined);
      const pendingLeft=channel.traceKind==='prediction'?scopePaths(points,channel,"left",windowSeconds,range,rateHz,'unconfirmed'):[];
      const pendingRight=channel.traceKind==='prediction'?scopePaths(points,channel,"right",windowSeconds,range,rateHz,'unconfirmed'):[];
      const hasValues=points.some(p=>scopeValue(p.sample,channel,"left")!==null || scopeValue(p.sample,channel,"right")!==null);
      const isInvalid=latest && scopeValue(latest.sample,channel,"left")===null && scopeValue(latest.sample,channel,"right")===null;
      const phaseUnavailable=!channel.traceKind&&channel.bit>=128&&(phaseStreamStatus==="disabled"||phaseStreamStatus==="unsupported");
      const message=phaseUnavailable?"设备尚未启用 A/B 相位遥测":!selected?(reception==="replay"?"此通道未记录":"此通道未采集 · 在通道设置中启用"):!points.length?(reception==="replay"?"此时间窗口内没有记录数据":"等待实时数据"):!hasValues||isInvalid?channel.unavailable:null;
      return <article className={`exo-scope-chart ${expanded===channel.bit?"expanded":""}`} key={channel.bit} aria-label={`${channel.title}波形`}>
        <header><div><h3>{channel.title}</h3><span>{channel.unit}{cursor!==null?` · 游标 ${cursor.toFixed(2)} s`:reception==="replay"?" · 记录采样":paused?" · 冻结采样":reception==="live"?" · 最新采样":points.length?" · 历史采样":" · 等待采样"}</span></div>
          <div className="exo-scope-readings">
            {showLeft&&<b className="left">L <strong>{format(read?scopeValue(read.sample,channel,"left"):null)}</strong></b>}
            {showRight&&<b className="right">R <strong>{format(read?scopeValue(read.sample,channel,"right"):null)}</strong></b>}
          </div><button type="button" className="exo-scope-expand" aria-label={`${expanded===channel.bit?"收起":"展开"}${channel.title}图`} onClick={()=>setExpanded(expanded===channel.bit?null:channel.bit)}>{expanded===channel.bit?"收起":"展开"}</button>
        </header>
        {channel.traceKind&&<p style={{fontSize:12,margin:"0 16px"}}>{channel.traceKind.startsWith('afo')?'AFO 并行辅助观测；不替代主相位或助力许可。':channel.traceKind==='frequency'?'同侧完整步态周期频率；不是左右合计步数/秒。':channel.traceKind==='frequencyRate'?'由连续已接受周期估计节奏变化，不代表人体加速度或转弯判定。':channel.traceKind==='uncertainty'?'事件残差、时序和频率偏差组成的工程指标；不是概率，也不直接控制助力。':channel.traceKind==='prediction'?'实线：有效估计；虚线：获取中或未确认预测。圆点为实际记录，竖标为复位；均不代表允许助力。':'仅相位层许可；实际输出还受启动状态、增益和电机保护约束。'}</p>}
        {channel.bit===32&&<p style={{fontSize:12,margin:"0 16px"}}>第二层输出的证据质量，仅诊断；不是准确率，也不直接缩放助力。</p>}
        {channel.bit===8&&<p style={{fontSize:12,margin:"0 16px"}}>统一控制时刻的有效参考；是否施力另看相位层许可。</p>}
        {read&&<div style={{fontSize:12,margin:"0 16px"}}>{(['left','right'] as const).map(side=>{
          const reason=channel.traceKind==='prediction'?internalPhaseStatus(read.sample,side).label:scopeMissingReason(read.sample,channel,side);
          return reason&&(side==='left'?showLeft:showRight)?<span key={side}>{side==='left'?'L':'R'}：{reason}　</span>:null;
        })}</div>}
        <div className="exo-scope-screen">
          <svg viewBox={`0 0 ${SCOPE_PLOT.width} ${SCOPE_PLOT.height}`} role="img" aria-label={`${channel.title}最近${windowSeconds}秒左右髋波形`}
            onPointerMove={event=>{const rect=event.currentTarget.getBoundingClientRect();const x=(event.clientX-rect.left)/rect.width*SCOPE_PLOT.width;
              setCursor(Math.max(-windowSeconds,Math.min(0,(x-SCOPE_PLOT.left)/(SCOPE_PLOT.right-SCOPE_PLOT.left)*windowSeconds-windowSeconds)));}}
            onClick={()=>{if(reception!=="replay"&&points.length) {
              const p=cursor===null?points.at(-1)!:points.reduce((a,b)=>Math.abs(a.seconds-cursor)<Math.abs(b.seconds-cursor)?a:b);
              setSelectedTrace(p.sample);setTraceOpen(true);
            }}}
            onPointerLeave={()=>setCursor(null)}>
            <defs><clipPath id={`scope-clip-${channel.bit}`}><rect x={SCOPE_PLOT.left} y={SCOPE_PLOT.top} width={SCOPE_PLOT.right-SCOPE_PLOT.left} height={SCOPE_PLOT.bottom-SCOPE_PLOT.top}/></clipPath></defs>
            {[0,1,2,3,4].map(i=>{const v=range[1]-(range[1]-range[0])*i/4, y=scopeY(v,range);return <g key={`y${i}`}><line x1={SCOPE_PLOT.left} x2={SCOPE_PLOT.right} y1={y} y2={y} className="grid"/><text x={SCOPE_PLOT.left-8} y={y+4} textAnchor="end">{Math.abs(v)<0.001?"0":v.toFixed(Math.abs(v)<1?2:1)}</text></g>;})}
            {[0,1,2,3,4,5].map(i=>{const s=-windowSeconds+windowSeconds*i/5,x=scopeX(s,windowSeconds);return <g key={`x${i}`}><line x1={x} x2={x} y1={SCOPE_PLOT.top} y2={SCOPE_PLOT.bottom} className="grid"/><text x={x} y={225} textAnchor={i===0?"start":i===5?"end":"middle"}>{s===0?"0 s":`${s.toFixed(1)} s`}</text></g>;})}
            {range[0]<=0&&range[1]>=0&&<line x1={SCOPE_PLOT.left} x2={SCOPE_PLOT.right} y1={scopeY(0,range)} y2={scopeY(0,range)} className="zero"/>}
            {channel.bit===8 && phaseOrigin===IC_ESTIMATE_ORIGIN && <g><line x1={SCOPE_PLOT.left} x2={SCOPE_PLOT.right} y1={scopeY(60,range)} y2={scopeY(60,range)} stroke="#94a3b8" strokeDasharray="5 5"/><text x={SCOPE_PLOT.right-4} y={scopeY(60,range)-5} textAnchor="end">60% 参考</text></g>}
            <g clipPath={`url(#scope-clip-${channel.bit})`}>
              {showLeft&&pathsLeft.map((d,i)=><path key={`l${i}`} d={d} className="left"/>)}
              {showRight&&pathsRight.map((d,i)=><path key={`r${i}`} d={d} className="right"/>)}
              {showLeft&&pendingLeft.map((d,i)=><path key={`pl${i}`} d={d} strokeDasharray="3 5" opacity={.6} className="left"/>)}
              {showRight&&pendingRight.map((d,i)=><path key={`pr${i}`} d={d} strokeDasharray="3 5" opacity={.6} className="right"/>)}
              {channel.traceKind==='prediction'&&points.flatMap(p=>(['left','right'] as const).flatMap(side=>{
                const value=scopeValue(p.sample,channel,side);
                if(value===null||!(side==='left'?showLeft:showRight))return [];
                const state=internalPhaseStatus(p.sample,side);
                return [<circle key={`${side}:${p.sample.sampleSequence}`} cx={scopeX(p.seconds,windowSeconds)} cy={scopeY(value,range)} r={1.5}
                  fill={side==='left'?'#18b8f4':'#ff8c59'} opacity={state.confirmed?1:.6}><title>{side==='left'?'左':'右'}采样 {p.sample.sampleSequence}：{value.toFixed(2)}% · {state.label}</title></circle>];
              }))}
              {[8,128,256,512].includes(channel.bit)&&resets.filter(m=>m.side===0?showLeft:showRight).map(m=><g key={m.key}>
                <line x1={scopeX(m.seconds,windowSeconds)} x2={scopeX(m.seconds,windowSeconds)} y1={SCOPE_PLOT.top} y2={SCOPE_PLOT.bottom}
                  stroke={m.side===0?'#18b8f4':'#ff8c59'} strokeDasharray="2 4" opacity={.7}/>
                <text x={scopeX(m.seconds,windowSeconds)+3} y={SCOPE_PLOT.top+12+(m.side*13)}>{m.side===0?'左':'右'}复位</text>
                <title>{m.side===0?'左':'右'}第 {m.count} 次复位：{m.reason}</title>
              </g>)}
              {channel.bit===8&&markers.filter(m=>m.side===0?showLeft:showRight).map(m=><line key={`${m.side}:${m.event.coordinateEpoch}:${m.event.id}`}
                x1={scopeX(m.seconds,windowSeconds)} x2={scopeX(m.seconds,windowSeconds)} y1={SCOPE_PLOT.top} y2={SCOPE_PLOT.bottom}
                stroke={m.side===0?'#18b8f4':'#ff8c59'} strokeDasharray={m.event.accepted?'3 6':'1 4'} opacity={.6}>
                <title>{m.side===0?'左':'右'}髋{m.event.kind===1?'屈髋峰':'伸髋峰'} #{m.event.id} · te={m.event.teUs} μs · tc={m.event.tcUs} μs · {m.event.accepted?'接受':'拒绝'}</title>
              </line>)}
              {cursor!==null&&<line x1={scopeX(cursor,windowSeconds)} x2={scopeX(cursor,windowSeconds)} y1={SCOPE_PLOT.top} y2={SCOPE_PLOT.bottom} className="cursor"/>}
            </g>
          </svg>
          {message&&<p className="exo-scope-empty">{message}</p>}
        </div>
        <footer><span>{reception==="replay"?(paused?"历史回放 · 已暂停":"历史回放 · 播放中"):paused?"显示冻结 · 采集继续":reception==="live"?"实时滚动":reception==="stale"?"数据中断 · 保留历史":reception==="disconnected"?"连接断开 · 历史波形":"等待采集"}</span><span>{channel.traceKind?.startsWith('afo')?'AFO 样本时间 · 摘要精度 4 ms':clockLabel} · {points.length} 个时刻</span></footer>
      </article>;
    }})),
    {id:"ble-imu",title:"IMU 姿态角",render:()=> <BleImuScope samples={points.map(p=>p.sample)} windowSeconds={windowSeconds} autoScale={autoScale} paused={paused} reception={reception}/>},
  ]}>
    <details className="exo-scope-settings exo-phase-trace" style={{gridColumn:'1 / -1'}} open={traceOpen} onToggle={e=>setTraceOpen(e.currentTarget.open)}>
      <summary>逐帧追溯{traceSample?` · 采样 ${traceSample.sampleSequence}`:''}</summary>
      {traceOpen&&<>
        {reception!=="replay"&&selectedTrace&&<button type="button" className="exo-button ghost" onClick={()=>setSelectedTrace(null)}>跟随最新帧</button>}
        <PhaseFrameDetails sample={traceSample}/>
      </>}
    </details>
  </WaveformGrid>;
}
