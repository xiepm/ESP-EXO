"use client";
import {useEffect,useLayoutEffect,useId,useMemo,useRef,useState} from "react";
import {attitudeAxisValue} from '@/lib/exo-attitude';
import {bleImuWindow,bleImuPaths} from '@/lib/exo-ble-imu';
import type {TelemetrySamplePoint} from '@/lib/exo-telemetry-stream';
const colors=['#18b8f4','#ff8c59','#55cd8e'];
export default function BleImuScope({samples,windowSeconds,autoScale,paused,reception}:{samples:readonly TelemetrySamplePoint[];windowSeconds:number;autoScale:boolean;paused:boolean;reception:string}){
 const [clock,setClock]=useState(0),trace=useRef<SVGGElement>(null);
 const clipId=useId().replaceAll(':','');
 const points=useMemo(()=>bleImuWindow(samples,0,windowSeconds),[samples,windowSeconds]);
 const latest=points.at(-1),end=latest?latest.r.receivedMs-latest.seconds*1000:0;
 const moving=reception==='live'&&!paused;
 useEffect(()=>{if(!moving)return;const timer=setInterval(()=>setClock(Date.now()),250);return()=>clearInterval(timer);},[moving]);
 // Move only the existing SVG traces on animation frames. Never synthesize,
 // filter or extrapolate sensor values, and never rerender the whole console.
 useLayoutEffect(()=>{
  const element=trace.current;if(!element)return;
  if(!moving||!end){element.removeAttribute('transform');return;}
  let frame=0;const wall=Date.now(),mono=performance.now();
  function animate(){const elapsed=Math.max(0,wall+performance.now()-mono-end);element!.setAttribute('transform',`translate(${-elapsed/1000/windowSeconds*584} 0)`);frame=requestAnimationFrame(animate);}
  animate();return()=>cancelAnimationFrame(frame);
 },[end,moving,windowSeconds]);
 const stale=moving&&!!latest&&clock-latest.r.receivedMs>1500,valid=latest?.valid&&!stale;
 const range=useMemo<[number,number]>(()=>{
  if(!autoScale)return [-180,180];
  const values=points.filter(p=>p.valid).flatMap(p=>p.r.values);
  if(!values.length)return [-180,180];
  const lo=Math.min(...values),hi=Math.max(...values),pad=Math.max((hi-lo)*.1,1);
  // Round outward to reduce tiny scale changes; never crop valid values.
  return [Math.floor((lo-pad)/5)*5,Math.ceil((hi+pad)/5)*5];
 },[points,autoScale]);
 const paths=useMemo(()=>[0,1,2].map(i=>bleImuPaths(points,i,windowSeconds,range)),[points,windowSeconds,range]);
 const intervals=points.slice(1).flatMap((p,i)=>{const before=points[i],dt=p.r.receivedMs-before.r.receivedMs;return p.valid&&before.valid&&p.session===before.session&&p.stream===before.stream&&dt>0&&dt<=1500?[dt]:[];}).slice(-20);
 const hz=intervals.length?1000*intervals.length/intervals.reduce((a,b)=>a+b,0):null;
 return <article className="exo-scope-chart" aria-label="IMU 姿态角蓝牙波形">
  <header><div><h3>IMU 姿态角</h3><span>° · {reception==='replay'?'记录回放':paused?'显示冻结':stale?'数据中断':latest?'蓝牙姿态读取':'等待蓝牙数据'}{valid&&hz?` · ${hz.toFixed(1)} Hz`:''}</span></div>
   <div className="exo-scope-readings">{['X 横滚','Y 俯仰','Z 航向'].map((label,i)=><b key={label} style={{color:colors[i]}}>{label} <strong>{valid?attitudeAxisValue(latest.r.values,i)?.toFixed(2)??'—':'—'}</strong></b>)}</div></header>
  <div className="exo-scope-screen"><svg viewBox="0 0 650 230" role="img" aria-label="IMU 姿态角蓝牙时间轴">
   <defs><clipPath id={clipId}><rect x="48" y="20" width="584" height="170"/></clipPath></defs>
   {[0,1,2,3,4].map(i=><g key={i}><line x1="48" x2="632" y1={20+i*42.5} y2={20+i*42.5} className="grid"/><text x="44" y={24+i*42.5} textAnchor="end">{(range[1]-(range[1]-range[0])*i/4).toFixed(1)}</text></g>)}
   {[0,1,2,3,4].map(i=><text key={i} x={48+i*146} y="218" textAnchor={i===0?'start':i===4?'end':'middle'}>{(-windowSeconds+windowSeconds*i/4).toFixed(1)} s</text>)}
   <g clipPath={`url(#${clipId})`}><g ref={trace} data-attitude-traces="true">{paths.flatMap((axis,i)=>axis.map((d,j)=><path key={`${i}:${j}`} d={d} fill="none" stroke={colors[i]} strokeWidth="1.8"/>))}</g></g>
  </svg>{(!latest||!valid)&&<p className="exo-scope-empty">{!latest?reception==='replay'?'这段记录未包含姿态角':'等待蓝牙姿态读取，开启遥测后自动更新':stale?'姿态读取中断，保留历史波形':'姿态未就绪或数据无效；启动时请保持静止至少 2 秒'}</p>}</div>
  <details className="exo-scope-hint"><summary>板坐标 · 安装未标定{latest?.r.page===0&&valid?latest.r.magFused?' · 磁校正参与':' · 本次无磁校正':''}</summary>
   主控四元数解算，ZYX 欧拉角，非累计转角。磁航向不等于真北，无磁校正时可能漂移。俯仰接近 ±90° 时横滚、航向暂停显示。</details>
  <footer><span>网页接收时间 · 非同帧同步 · 无补点</span><span>{latest?`数据年龄 ${latest.r.ageMs} ms · 请求 ${latest.r.receivedMs-latest.r.requestStartedMs} ms`:''}</span></footer>
 </article>;
}
