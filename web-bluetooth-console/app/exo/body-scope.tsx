"use client";
import WaveformGrid from "./waveform-grid";
import {useEffect,useMemo,useRef,useState,type ReactNode} from 'react';
import {BODY_CHANNELS,appendBodyFrame,bodyCsv,bodyJsonl,bodyPaths,bodyUs,bodyValue,parseBodyFile,type BodyBundle,type BodyFrame} from '@/lib/exo-body-record';
import {BodyUsbReader} from '@/lib/exo-body-usb';
import {browserSerial} from '@/lib/exo-usb-diagnostics';
import {listBodySaved,loadBodySaved,saveBodyChunk,type BodySaved} from '@/lib/exo-body-storage';
const colors=['#18b8f4','#ff8c59','#55cd8e'];
export default function BodyScope({expectedBoot,usbBusy=false,visible=true,synchronized=false,externalReplay=false,onSynchronizedChange,children}:{expectedBoot?:number;usbBusy?:boolean;visible?:boolean;synchronized?:boolean;externalReplay?:boolean;onSynchronizedChange:(value:boolean)=>void;children:ReactNode}) {
 const showSynchronized=synchronized&&!externalReplay;
 const reader=useRef<BodyUsbReader|null>(null),live=useRef<BodyBundle|null>(null),saved=useRef<BodySaved|null>(null);
 const stored=useRef(0),chunk=useRef(0),queue=useRef(Promise.resolve()),stopping=useRef<Promise<void>|null>(null);
 const lastReceived=useRef(0),positionRef=useRef(0);
 const [stale,setStale]=useState(false);
 const [active,setActive]=useState(false),[busy,setBusy]=useState(false),[error,setError]=useState('');
 const [preview,setPreview]=useState<BodyFrame[]>([]),[count,setCount]=useState(0),[issues,setIssues]=useState<string[]>([]);
 const [history,setHistory]=useState<BodySaved[]>([]),[replay,setReplay]=useState<BodyBundle|null>(null),[position,setPosition]=useState(0),[playing,setPlaying]=useState(false);
 const [seconds,setSeconds]=useState(10),[auto,setAuto]=useState(true),[speed,setSpeed]=useState(1),[frozen,setFrozen]=useState(false);
 positionRef.current=position;
 const input=useRef<HTMLInputElement>(null),[selected,setSelected]=useState<BodyFrame|null>(null);
 const frozenRef=useRef(false);frozenRef.current=frozen;
 const refresh=()=>listBodySaved().then(setHistory).catch(e=>setError(`本地记录读取失败：${String(e)}`));
 function persist(complete=false){
  const b=live.current,s=saved.current;if(!b||!s)return;
  const frames=b.frames.slice(stored.current);if(!frames.length&&!complete)return;
  const index=chunk.current++;stored.current=b.frames.length;
  const meta={...s,count:stored.current,chunks:chunk.current,complete,issues:[...b.issues]};saved.current=meta;
  const bundle={...b,frames,issues:[...b.issues]};
  queue.current=queue.current.then(()=>saveBodyChunk(meta,bundle,index));
  void queue.current.catch(e=>{setError(`本地保存失败，请导出当前记录：${String(e)}`);void stop(false);});
 }
 async function finish(complete:boolean){
  const r=reader.current;reader.current=null;setBusy(true);setPlaying(false);
  try{await r?.disconnect();}catch(e){complete=false;setError(String(e));if(live.current)live.current.issues.push(String(e));}
  finally{setActive(false);persist(complete);await queue.current.catch(()=>{});if(live.current){setPreview(live.current.frames.slice(-3000));setCount(live.current.frames.length);setIssues([...live.current.issues]);}await refresh();setBusy(false);}
 }
 function stop(complete=true){if(stopping.current)return stopping.current;const p=finish(complete);stopping.current=p;p.finally(()=>{stopping.current=null;});return p;}
 const stopRef=useRef(stop);stopRef.current=stop;
 useEffect(()=>{void listBodySaved().then(setHistory).catch(e=>setError(String(e)));return ()=>{if(reader.current)void stopRef.current(false);};},[]);
 useEffect(()=>{if(!active)return;const timer=setInterval(()=>{const b=live.current;if(!b)return;setCount(b.frames.length);setIssues([...b.issues]);setStale(Date.now()-lastReceived.current>500);if(!frozenRef.current)setPreview(b.frames.slice(-3000));},100);return()=>clearInterval(timer);},[active]);
 useEffect(()=>{if(!playing||!replay||!visible||!showSynchronized)return;let previous=performance.now(),elapsed=Number(BigInt(replay.frames[positionRef.current].us)-BigInt(replay.frames[0].us));const timer=setInterval(()=>{const now=performance.now(),delta=(now-previous)*speed*1000;previous=now;elapsed+=delta;
  if(elapsed>=Number(BigInt(replay.frames.at(-1)!.us)-BigInt(replay.frames[0].us)))setPlaying(false);
  setPosition(p=>{const target=BigInt(replay.frames[0].us)+BigInt(Math.round(elapsed));let n=p;while(n+1<replay.frames.length&&BigInt(replay.frames[n+1].us)<=target)n++;return n;});
 },50);return()=>clearInterval(timer);},[playing,replay,speed,visible,showSynchronized]);
 async function connect(){
  const serial=browserSerial();if(!serial){setError('请使用支持 Web Serial 的电脑 Chrome / Edge，本地或 HTTPS 页面');return;}
  setBusy(true);setError('');setReplay(null);setPlaying(false);setFrozen(false);setSelected(null);
  try{
   const port=await serial.requestPort({filters:[{usbVendorId:0x303a,usbProductId:0x1001}]});
   const r=new BodyUsbReader(port,frame=>{lastReceived.current=Date.now();const b=live.current;if(!b)return;if(appendBodyFrame(b,frame)&&b.frames.length-stored.current>=100)persist();},message=>{setError(message);if(live.current)live.current.issues.push(message);void stop(false);},expectedBoot);
   reader.current=r;const meta=await r.connect();
   live.current={schema:'exo-body-v1',meta,frames:[],issues:[]};stored.current=0;chunk.current=0;queue.current=Promise.resolve();
   saved.current={id:crypto.randomUUID(),startedAt:new Date().toISOString(),count:0,chunks:0,complete:false,meta,issues:[]};
   await saveBodyChunk(saved.current,live.current,0);setPreview([]);setCount(0);setIssues([]);lastReceived.current=Date.now();setStale(false);setActive(true);onSynchronizedChange(true);r.start();
  }catch(e){setError(String(e));const r=reader.current;reader.current=null;await r?.disconnect().catch(()=>{});}finally{setBusy(false);}
 }
 function download(format:'jsonl'|'csv'|'log'){
  const b=replay??live.current;if(!b?.frames.length)return;const url=URL.createObjectURL(new Blob([format==='jsonl'?bodyJsonl(b):format==='csv'?bodyCsv(b):[b.meta.raw,...b.frames.map(f=>f.raw)].join('\n')+'\n'],{type:format==='jsonl'?'application/x-ndjson':'text/csv;charset=utf-8'}));
  const a=document.createElement('a');a.href=url;a.download=`imu-hip-${b.meta.bootId}-${b.meta.session}.${format}`;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
 }
 async function open(get:()=>Promise<BodyBundle>){setBusy(true);setError('');try{const b=await get();setReplay(b);setPosition(0);setPlaying(false);setSelected(null);onSynchronizedChange(true);}catch(e){setError(String(e));}finally{setBusy(false);}}
 const view=useMemo(()=>!showSynchronized?[]:replay?replay.frames.slice(Math.max(0,position-3000),position+1):preview,[showSynchronized,replay,position,preview]);
 const latest=view.at(-1),focus=showSynchronized?(selected??latest):undefined,end=latest?.us??'0';
 const points=useMemo(()=>view.filter(f=>Number(BigInt(end)-BigInt(f.us))<=seconds*1e6),[view,end,seconds]);
 const shownIssues=replay?replay.issues:issues;
 return <section className="exo-body-scope" aria-label="IMU与髋同步波形" style={{minWidth:0,overflowWrap:'anywhere'}}>
  <details className="exo-scope-settings exo-body-controls">
   <summary>IMU 同步采集与记录 · {active?'USB 正在记录':showSynchronized&&replay?'同步回放':count?'已保存同步数据':'未连接 USB'}</summary>
  <p>USB 同步采集会为下方同一组图提供 IMU、髋角和五类相位，并保存在同一份记录。IMU 为原始板坐标，安装未标定；采集入口要求助力关闭。</p>
  <div className="exo-export-row">
   <button className="exo-button primary" disabled={active||busy||usbBusy} onClick={()=>void connect()}>连接 USB 并开始同步记录</button>
   <button className="exo-button secondary" disabled={!active||busy} onClick={()=>void stop()}>停止并保存同步记录</button>
   <button className="exo-button ghost" disabled={!active||!!replay} onClick={()=>setFrozen(v=>!v)}>{frozen?'恢复同步实时显示':'冻结同步显示（继续记录）'}</button>
   <button className="exo-button secondary" disabled={busy} onClick={()=>input.current?.click()}>导入同步记录</button>
   <input type="file" hidden ref={input} aria-label="选择 IMU 同步记录文件" accept=".jsonl,.ndjson,.csv,.log,.txt" onChange={e=>{const file=e.target.files?.[0];e.target.value='';if(file)void open(async()=>{if(file.size>64*1024*1024)throw Error('文件超过 64 MB');return parseBodyFile(await file.text());});}}/>
   <button className="exo-button ghost" disabled={!((replay?.frames.length??0)||count)} onClick={()=>download('jsonl')}>导出同步 JSONL</button>
   <button className="exo-button ghost" disabled={!((replay?.frames.length??0)||count)} onClick={()=>download('csv')}>导出同步 CSV</button>
   <button className="exo-button ghost" disabled={!((replay?.frames.length??0)||count)} onClick={()=>download('log')}>导出原始同步日志（动作标定）</button>
  </div>
  {usbBusy&&<p>另一 USB 诊断连接正在使用端口，请先断开该连接。</p>}
  {error&&<p role="alert" className="exo-inline-warning">{error}</p>}
  <p role="status">{replay?`回放 ${replay.frames.length} 帧`:`本次接收 ${count} 帧`} · 缺口/异常 {shownIssues.length} 项 · 每 100 帧自动保存；每段上限 30000 帧。旧固件不支持时会提示，不会发送助力启动命令。</p>
  {!!shownIssues.length&&<details><summary>查看缺口和异常</summary>{[...new Set(shownIssues)].slice(-20).map((s,i)=><p key={i}>{s}</p>)}</details>}
  <details className="exo-scope-settings"><summary>已保存的 IMU 同步记录（{history.length}）</summary>
   <button className="exo-button ghost" onClick={()=>void refresh()}>刷新同步记录列表</button>
   {history.map(h=><div key={h.id} className="exo-export-row"><span>{new Date(h.startedAt).toLocaleString()} · {h.count} 帧 · {h.complete?'已结束':'未正常结束 / 采集中'}</span><button className="exo-button secondary" disabled={busy||!h.count} onClick={()=>void open(()=>loadBodySaved(h.id))}>回放同步记录</button></div>)}
  </details>
  </details>
  {showSynchronized&&<p className="exo-scope-hint" role="status">{replay?'同步记录回放':active?stale?'USB 数据中断 · 保留历史':'USB 同步采集并保存中':'同步采集已停止 · 保留历史'} · 髋部、相位与 IMU 共用主控时间轴</p>}
  {showSynchronized&&<div className="exo-scope-toolbar">
   <label>同步时间窗口<select aria-label="同步时间窗口" value={seconds} onChange={e=>setSeconds(Number(e.target.value))}>{[2,5,10,20,30].map(n=><option key={n} value={n}>{n} 秒</option>)}</select></label>
   <label>同步纵轴<select value={auto?'auto':'fixed'} onChange={e=>setAuto(e.target.value==='auto')}><option value="auto">自动量程</option><option value="fixed">固定量程</option></select></label>
  </div>}
  {showSynchronized&&replay&&<div className="exo-playback">
   <p>回放仅改变显示，正在进行的同步采集和保存继续。</p>
   <div className="exo-export-row"><button className="exo-button primary" onClick={()=>{if(position===replay.frames.length-1)setPosition(0);setPlaying(v=>!v);}}>{playing&&position<replay.frames.length-1?'暂停同步回放':'播放同步回放'}</button>
    <button className="exo-button ghost" onClick={()=>{setPlaying(false);setPosition(p=>Math.max(0,p-1));setSelected(null);}}>同步上一帧</button>
    <button className="exo-button ghost" onClick={()=>{setPlaying(false);setPosition(p=>Math.min(replay.frames.length-1,p+1));setSelected(null);}}>同步下一帧</button>
    <label>播放速度<select value={speed} onChange={e=>setSpeed(Number(e.target.value))}>{[.25,.5,1,2,4].map(n=><option key={n} value={n}>{n}×</option>)}</select></label>
    <button className="exo-button secondary" onClick={()=>{setReplay(null);setPlaying(false);setSelected(null);}}>退出同步回放</button></div>
   <input type="range" aria-label="同步回放进度" min={0} max={replay.frames.length-1} value={position} onChange={e=>{setPlaying(false);setPosition(Number(e.target.value));setSelected(null);}} style={{width:'100%'}}/>
   <output>帧 {position+1} / {replay.frames.length} · {Number(BigInt(replay.frames[position].us)-BigInt(replay.frames[0].us))/1e6} s</output>
  </div>}
  {showSynchronized&&<button className="exo-button ghost" onClick={()=>{setPlaying(false);onSynchronizedChange(false);}}>返回蓝牙实时显示</button>}
  {!showSynchronized&&(active||count>0||replay)&&<button className="exo-button ghost" onClick={()=>onSynchronizedChange(true)}>查看已有同步波形</button>}
  <div hidden={showSynchronized}>{children}</div>
  <div hidden={!showSynchronized}><WaveformGrid storageKey="exo-waveforms-body-v1" label="同步波形布局" items={
   BODY_CHANNELS.filter(c=>!['qmi','mag'].includes(c.source)).map(c=>({id:c.key,title:c.title,available:showSynchronized,render:()=>{let range:[number,number]=c.range;if(auto&&!c.phase){const values=points.flatMap(f=>c.labels.map((_,i)=>bodyValue(f,c,i))).filter((v):v is number=>v!==null);if(values.length){const lo=Math.min(...values),hi=Math.max(...values),pad=Math.max((hi-lo)*.1,.05);range=[lo-pad,hi+pad];}}
    return <article className="exo-scope-chart" key={c.key} aria-label={`${c.title}同步波形`}>
     <header><div><h3>{c.title}</h3><span>{c.unit} · {!showSynchronized?'等待数据':replay?'回放':frozen?'冻结':active&&!stale?'实时':'历史 / 等待'}</span></div><div className="exo-scope-readings">{c.labels.map((label,i)=><b key={label} style={{color:colors[i]}}>{label} <strong>{focus?bodyValue(focus,c,i)?.toFixed(2)??'—':'—'}</strong></b>)}</div></header>
     <div className="exo-scope-screen"><svg viewBox="0 0 650 230" role="img" aria-label={`${c.title}同步时间轴`} onClick={e=>{const rect=e.currentTarget.getBoundingClientRect(),x=(e.clientX-rect.left)/rect.width*650;const offset=(x-632)/584*seconds*1e6;const distance=(f:BodyFrame)=>Math.abs(Number(BigInt(f.us)-BigInt(end))-offset);const closest=points.reduce<BodyFrame|undefined>((a,b)=>!a||distance(b)<distance(a)?b:a,undefined);setSelected(closest??null);}}>
      {[0,1,2,3,4].map(i=><g key={i}><line x1="48" x2="632" y1={20+i*42.5} y2={20+i*42.5} className="grid"/><text x="44" y={24+i*42.5} textAnchor="end">{(range[1]-(range[1]-range[0])*i/4).toFixed(1)}</text></g>)}
      {[0,1,2,3,4].map(i=><text key={i} x={48+i*146} y="218" textAnchor={i===0?'start':i===4?'end':'middle'}>{(-seconds+seconds*i/4).toFixed(1)} s</text>)}
      {c.labels.flatMap((_,i)=>bodyPaths(points,c,i,end,seconds,range).map((d,j)=><path key={`${i}:${j}`} d={d} fill="none" stroke={colors[i]} strokeWidth="1.8"/>))}
     </svg>{!latest&&<p className="exo-scope-empty">{externalReplay?'此记录未包含 IMU 数据':'等待 USB 同步数据，或导入同步记录'}</p>}</div>
     {c.source==='attitude'&&<p className="exo-scope-hint">板坐标 · 人体轴向未标定 · ZYX 欧拉角，非累计转角 · 俯仰接近 ±90° 时横滚、航向暂停显示。{focus&&(focus.words[28]&16)?'本次使用磁场校正，磁航向不等于真北。':'本次未使用磁场校正，航向可能漂移。'}</p>}
     <footer><span>{c.source==='attitude'?'主控四元数 · 姿态源时间':c.source==='qmi'||c.source==='mag'?'芯片原始轴 · 主控读取完成时间':c.source==='afo'?'AFO 源采样时间':'主控时间'} · 无补点</span></footer>
    </article>;}}))}
  /></div>
  <details hidden={!showSynchronized} className="exo-scope-settings"><summary>同步逐帧追溯{focus?` · 记录 ${focus.id}`:''}</summary>
   {selected&&<button className="exo-button ghost" onClick={()=>setSelected(null)}>跟随当前同步帧</button>}
   {focus&&<><p>boot {focus.meta.bootId} · session {focus.meta.session} · 控制序号 {focus.sequence} · 坐标代次 {focus.epoch}</p><p>固件 {focus.meta.firmware} · ELF {focus.meta.elfSha256}</p>
    <p>控制时间 {focus.us} μs · IMU 发布时间 {bodyUs(focus.words,7)} μs</p><p>六轴源 {bodyUs(focus.words,11)} μs / 代次 {focus.words[16]} / 样本 {focus.words[15]} · 磁源 {bodyUs(focus.words,18)} μs / 代次 {focus.words[23]} / 样本 {focus.words[22]}</p>
    <p>有效位 {focus.flags} · 姿态标定代次 {focus.words[25]} · 安装未标定 · {focus.flags&8?'九轴主控时间偏差合格':'九轴未满足共同有效/时间偏差条件'}（不是硬件同步采样）</p>
    <p>左/右 AFO 映射事件 {bodyUs(focus.words,138)} / {bodyUs(focus.words,186)} · 左/右相位层许可 {focus.words[120]&4?'允许':'不允许'} / {focus.words[168]&4?'允许':'不允许'}</p></>}
  </details>
 </section>;
}
