"use client";
import {useEffect,useMemo,useState,type MouseEvent} from "react";
import {GAUSSIAN_FIELDS,GAUSSIAN_STORAGE_KEY,gaussianDefaults,validGaussianDraft,gaussianComponents,gaussianMaximum,gaussianWithMaximum,validGaussianSettings,type GaussianDraft,type GaussianParameters} from "@/lib/exo-gaussian-tuning";
import {gaitDefaults,gaitAt,gaitSeries,gaitCSV} from "@/lib/exo-gaussian-gait";

type Props={onDraft:(d:GaussianDraft)=>void;onSave:(d:GaussianDraft)=>void;onRead:()=>void;
 savedMaximum:number|null;deviceMaximum:number|null;deviceSupported:boolean;canSave:boolean;deviceMessage:string;execution:number;onExecution:(n:number)=>void;};
export default function GaussianTuning({onDraft,onSave,onRead,savedMaximum,deviceMaximum,deviceSupported,canSave,deviceMessage,execution,onExecution}:Props){
 const [draft,setDraft]=useState<GaussianDraft>(gaussianDefaults);
 const gait=useMemo(gaitDefaults,[]);
 const [bilateral,setBilateral]=useState(true);
 const [side,setSide]=useState<'left'|'right'>('left');
 const [components,setComponents]=useState(true),[fixed,setFixed]=useState(false),[cursor,setCursor]=useState(1.25);
 const [message,setMessage]=useState('尚未保存本地草稿');
 useEffect(()=>{try{const raw=localStorage.getItem(GAUSSIAN_STORAGE_KEY);if(raw){const s=JSON.parse(raw),d=s.draft??s;
  if(validGaussianDraft(d)){setDraft({...d,maximumNm:gaussianMaximum(d)});setBilateral(s.bilateral===true&&JSON.stringify(d.left)===JSON.stringify(d.right));setMessage('已恢复本浏览器草稿，请核对设备读回');}}}catch{setMessage('无法读取本地草稿，使用默认参数');}},[]);
 useEffect(()=>onDraft(draft),[draft,onDraft]);
 const change=(d:GaussianDraft)=>{setDraft(d);setMessage('草稿已修改，尚未写入设备');};
 const valid=validGaussianSettings(draft);
 const maximum=gaussianMaximum(draft);
 const edit=(key:keyof GaussianParameters,value:number)=>{
  const leg={...draft[side],[key]:value};
  change({...draft,[side]:leg,...(bilateral?{left:{...leg},right:{...leg}}:{})});
 };
 const model=useMemo(()=>valid?gaitSeries(gait,draft,side):null,[gait,draft,side,valid]);
 const template=useMemo(()=>valid?Array.from({length:501},(_,i)=>({phase:i/5,...gaussianComponents(draft,side,i/5)!})):[],[draft,side,valid]);
 const at=model?gaitAt(model.tl.total*cursor/100,gait,draft,side,model.tl):null;
 const limit=fixed&&valid?Math.max(.05,maximum):Math.max(.05,...template.flatMap(p=>[Math.abs(p.extension),Math.abs(p.flexion),Math.abs(p.total)]))*1.12;
 const x=(v:number,max:number)=>50+v/max*520,y=(v:number,min:number,max:number)=>225-(v-min)/(max-min)*195;
 const axis=(xmin:number,xmax:number,ymin:number,ymax:number,xlabel:string,ylabel:string)=><>
  {[0,.25,.5,.75,1].map(r=><g key={r}><line x1="50" x2="570" y1={30+195*r} y2={30+195*r} stroke="currentColor" opacity=".15"/><text x="43" y={34+195*r} textAnchor="end">{(ymax-(ymax-ymin)*r).toFixed(1)}</text><line x1={50+520*r} x2={50+520*r} y1="30" y2="225" stroke="currentColor" opacity=".12"/><text x={50+520*r} y="245" textAnchor="middle">{(xmin+(xmax-xmin)*r).toFixed(1)}</text></g>)}
  <text x="50" y="16">{ylabel}</text><text x="310" y="268" textAnchor="middle">{xlabel}</text>
 </>;
 function seek(e:MouseEvent<SVGSVGElement>){const r=e.currentTarget.getBoundingClientRect();setCursor(Math.max(0,Math.min(100,((e.clientX-r.left)/r.width*600-50)/520*100)));}
 function timelineChart(kind:'angle'|'phase'|'torque'){
  const rows=model?.rows??[],total=model?.tl.total??1;
  const a=rows.map(r=>r.angle),min=kind==='angle'?Math.min(...a,0)-4:kind==='phase'?0:-limit;
  const max=kind==='angle'?Math.max(...a,1)+4:kind==='phase'?100:limit;
  const keys=kind==='angle'?['angle'] as const:kind==='phase'?['reference','input'] as const:['referenceTorque','inputTorque'] as const;
  const titles={angle:'参考步态 · 合成分段髋角',phase:'参考相位与助力输入相位',torque:'参考相位与输入相位的力矩'};
  return <figure><figcaption>{titles[kind]}<span>{kind==='angle'?`${gait.cycles} 个周期 · 紫色髋角 / 蓝色伸髋谷 / 橙色 85% 过渡点`:'蓝色参考 / 橙色虚线输入'}</span></figcaption>
   <svg viewBox="0 0 600 280" role="img" aria-label={titles[kind]} onClick={seek}>{axis(0,total,min,max,'时间 / s',kind==='angle'?'髋角 / °':kind==='phase'?'相位 / %':'力矩 / N·m')}
    {model?.tl.bounds.map((t,i)=><g key={i}><line x1={x(t,total)} x2={x(t,total)} y1="30" y2="225" stroke="#8493a0" opacity=".45" strokeDasharray="2 4"/>{i<gait.cycles&&<text x={x((t+model.tl.bounds[i+1])/2,total)} y="40" textAnchor="middle">{i+1}</text>}</g>)}
    {keys.map((key,k)=><path key={key} data-series={key} stroke={kind==='angle'?'#8356c5':k?'#e97834':'#1585c2'} strokeDasharray={k?'6 4':undefined}
      d={rows.map((r,i)=>`${!i||(kind==='phase'&&Math.abs(r[key]-rows[i-1][key])>50)?'M':'L'}${x(r.time,total).toFixed(2)},${y(r[key],min,max).toFixed(2)}`).join(' ')}/>)}
    {kind==='angle'&&model?.tl.durations.flatMap((T,i)=>[gait.valley/100,.85].map((p,j)=>{const v=gaitAt(model.tl.bounds[i]+T*p,gait,draft,side,model.tl);return <circle key={`${i}-${j}`} cx={x(v.time,total)} cy={y(v.angle,min,max)} r="3" fill={j?'#e97834':'#1585c2'}/>;}))}
    {at&&<><line x1={x(at.time,total)} x2={x(at.time,total)} y1="30" y2="225" stroke="#81929e" strokeDasharray="4 4"/>{keys.map((key,k)=><circle key={key} cx={x(at.time,total)} cy={y(at[key],min,max)} r="4" fill={k?'#e97834':'#1585c2'}/>)}</>}
   </svg></figure>;
 }
 function download(name:string,text:string){const url=URL.createObjectURL(new Blob([text],{type:'text/plain;charset=utf-8'}));const a=document.createElement('a');a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);}
 return <section className="exo-gaussian-tuning" aria-label="双高斯联动调参">
  <div className="exo-card-heading"><div><p className="exo-kicker">步态—相位—助力力矩</p><h3>双高斯联动调参</h3></div><span className="exo-state-chip muted">合成参考 · 非实测</span></div>
  <p className="exo-motion-note">参考步态按 MATLAB 三段 Bézier 模型生成。实际助力使用主估计器的最终有效参考，AFO 保持并行辅助；参考步态固定用于预览，不写入控制链路。</p>
  <div className="exo-assist-maximum">
   <label><span>最大幅值（N·m）</span><div><input aria-label="高斯最大幅值（N·m）" type="number" min="0" max="30" step="0.001" value={Number.isFinite(maximum)?maximum:''} onChange={e=>change(gaussianWithMaximum(draft,e.target.value===''?NaN:Number(e.target.value)))}/><b>N·m</b></div></label>
   <p>设备已保存：<strong>{savedMaximum===null?'尚未读取':`${savedMaximum.toFixed(3)} N·m`}</strong></p>
   <small>伸髋、屈髋幅值的调节上限，也是写入设备的最大附加助力力矩。调低时，超过上限的双侧幅值会同步降低；不叠加百分比等级。</small>
   <p>设备允许上限：{deviceMaximum===null?'待读取':`${deviceMaximum.toFixed(3)} N·m`}。预览最多 30 N·m，写入仍按设备上限校验。</p>
  </div>
  <div className="exo-gaussian-layout"><div className="exo-gaussian-controls">
   <label>编辑侧别<select aria-label="高斯编辑侧别" value={side} onChange={e=>setSide(e.target.value as typeof side)}><option value="left">LEFT · 左髋</option><option value="right">RIGHT · 右髋</option></select></label>
   <label className="exo-gaussian-check"><input aria-label="双侧相同配置" type="checkbox" checked={bilateral} onChange={e=>{setBilateral(e.target.checked);if(e.target.checked)change({...draft,left:{...draft[side]},right:{...draft[side]}});}}/>双侧相同配置</label>
   <p className="exo-motion-note">{bilateral?'已联动：左右侧的六个曲线参数同步修改。':'左右侧独立修改；勾选后以当前侧参数同步双侧。'}</p>
   <div>{GAUSSIAN_FIELDS.map(([key,label,unit,min,fieldMax,step])=>{
    const max=key==='extAmplitude'||key==='flexAmplitude'?(Number.isFinite(maximum)?maximum:0):fieldMax;
    return <div className="exo-gaussian-field" key={key}>
    <label htmlFor={`gaussian-${key}`}>{label}（{unit}）</label><input id={`gaussian-${key}`} aria-label={`${label}数值`} type="number" min={min} max={max} step={key==='extAmplitude'||key==='flexAmplitude'?.001:step} value={Number.isFinite(draft[side][key])?draft[side][key]:''} onChange={e=>edit(key,e.target.value===''?NaN:Number(e.target.value))}/>
    <input aria-label={`${label}滑块`} type="range" min={min} max={max} step={key==='extAmplitude'||key==='flexAmplitude'?.001:step} value={Number.isFinite(draft[side][key])?Math.max(min,Math.min(max,draft[side][key])):min} onChange={e=>edit(key,Number(e.target.value))}/>
    <div className="exo-gaussian-range-labels"><span>{min} {unit}</span><span>{max} {unit}</span></div>
   </div>})}</div>
  </div><div className="exo-gaussian-preview"><div className="exo-gaussian-charts exo-gaussian-four">
   {!valid&&<p role="alert">参数无效，预览和导出已暂停。检查最大幅值、双侧幅值、中心及 σ。</p>}
   {timelineChart('angle')}{timelineChart('phase')}{timelineChart('torque')}
   <figure><figcaption>{side==='left'?'左髋':'右髋'} · 单周期双高斯模板<span>伸髋蓝虚线 / 屈髋橙虚线 / 合成黑 · 方块参考相位 / 圆点输入相位</span></figcaption>
    <svg viewBox="0 0 600 280" role="img" aria-label="双高斯模板预览">{axis(0,100,-limit,limit,'步态相位 / %','力矩 / N·m')}
     {(components?['extension','flexion','total'] as const:['total'] as const).map(key=><path key={key} data-curve={key} stroke={key==='total'?'#1b3043':key==='extension'?'#1585c2':'#e97834'} strokeDasharray={key==='total'?undefined:'6 4'} d={template.map((r,i)=>`${i?'L':'M'}${x(r.phase,100).toFixed(2)},${y(r[key],-limit,limit).toFixed(2)}`).join(' ')}/>)}
     {at&&<><rect x={x(at.reference,100)-4} y={y(at.referenceTorque,-limit,limit)-4} width="8" height="8" fill="#1585c2"/><circle cx={x(at.input,100)} cy={y(at.inputTorque,-limit,limit)} r="4" fill="#e97834"/></>}
    </svg></figure>
  </div>
  <div className="exo-gaussian-options">
   <p className="exo-motion-note">正屈髋 / 负伸髋。幅值决定大小，中心决定时机，σ 决定宽度；滑条全程对应标注范围。</p>
   <button className="exo-button ghost" disabled={!validGaussianDraft(draft)} onClick={()=>change({...draft,[side==='left'?'right':'left']:{...draft[side]}})}>复制当前侧到{side==='left'?'右':'左'}髋</button>
   <label>曲线公式<select aria-label="高斯曲线公式" value={draft.kernel} onChange={e=>change({...draft,kernel:e.target.value as GaussianDraft['kernel']})}><option value="matlab">MATLAB · 环形距离高斯</option><option value="firmware">旧版 · 周期高斯</option></select></label>
   <label className="exo-gaussian-check"><input type="checkbox" checked={draft.reverse} onChange={e=>change({...draft,reverse:e.target.checked})}/>整体反向</label>
   <label className="exo-gaussian-check"><input type="checkbox" checked={components} onChange={e=>setComponents(e.target.checked)}/>显示双高斯分量</label>
   <label className="exo-gaussian-check"><input type="checkbox" checked={fixed} onChange={e=>setFixed(e.target.checked)}/>固定力矩纵轴 ±最大幅值</label>
  <label className="exo-gaussian-cursor">观察时刻（总时段） {cursor.toFixed(2)}%<input aria-label="高斯观察时刻" type="range" min="0" max="100" step=".01" value={cursor} onChange={e=>setCursor(Number(e.target.value))}/></label>
  </div></div></div>

  <div className="exo-gaussian-readout" role="status">{at?<>
   <p>t={at.time.toFixed(4)} s · 第 {at.cycle} 周期 · 局部相位 {(at.localPhase*100).toFixed(2)}% · {['伸髋段','屈髋回升段','末段过渡'][at.stage]} · 角度 {at.angle.toFixed(2)}° · 角速度 {at.velocity.toFixed(2)}°/s</p>
   <p>参考 / 输入相位 {at.reference.toFixed(2)}% / {at.input.toFixed(2)}% · 对应力矩 {at.referenceTorque.toFixed(3)} / {at.inputTorque.toFixed(3)} N·m · 差值 {(at.inputTorque-at.referenceTorque).toFixed(3)} N·m</p>
   <p>环形相位差 {at.error.toFixed(2)} 百分点 · 累计偏差 {at.drift.toFixed(2)} 百分点 · 本周期 {at.period.toFixed(3)} s · 等效输入周期 {(at.period/gait.rate).toFixed(3)} s</p>
  </>:'参数无效，暂停同步读数'}</div>
  <div className="exo-export-row"><button className="exo-button ghost" onClick={()=>{change(gaussianDefaults());setBilateral(true);setCursor(1.25);}}>恢复默认参数</button>
   <button className="exo-button secondary" disabled={!valid} onClick={()=>download('gaussian-gait-preview.csv',gaitCSV(gait,draft,side))}>导出联动数据 CSV</button>
   <button className="exo-button ghost" disabled={!valid} onClick={()=>download('gaussian-design.json',JSON.stringify({draft,gait,bilateral},null,2))}>导出曲线 JSON</button>
   <button className="exo-button ghost" disabled={!valid} onClick={()=>{try{localStorage.setItem(GAUSSIAN_STORAGE_KEY,JSON.stringify({draft,gait,bilateral}));setMessage('已保存到本浏览器，设备参数需单独写入并核对');}catch{setMessage('本地保存失败，请导出草稿');}}}>保存曲线到本浏览器</button></div>
  <p className="exo-motion-note">{message}</p>
  <div className="exo-gaussian-device"><h4>设备曲线</h4>
   <p>按左右幅值直接配置 N·m，不再叠加百分比等级。设定的输出上限：{valid?maximum.toFixed(3):'—'} N·m；仍受固件硬上限、相位许可及动态保护约束。</p>
   <p>合成预览幅值可到 30 N·m；设备允许上限 {deviceMaximum===null?"待读取":`${deviceMaximum.toFixed(3)} N·m`}，设备 σ 最小为 2%。写入超限参数会被拒绝。</p>
   <label>运行方式<select aria-label="高斯运行方式" value={execution} disabled={!canSave} onChange={e=>onExecution(Number(e.target.value))}><option value="1">观察模式 · SHADOW</option><option value="2">真实助力 · ACTIVE</option><option value="0">关闭附加助力</option></select></label>
   <div className="exo-export-row"><button className="exo-button primary" disabled={!canSave||!valid} onClick={()=>onSave(draft)}>写入双侧曲线并读回</button><button className="exo-button ghost" disabled={!deviceSupported||!canSave} onClick={onRead}>核对设备曲线</button></div>
   <p role="status">{deviceMessage||(!deviceSupported?'需连接 0.11.45 / 0.11.46 / 0.11.47 固件后写入；当前可离线调参。':'仅在 IDLE 写入，START 锁存；保存不会启动。')}</p>
  </div>
 </section>;
}
