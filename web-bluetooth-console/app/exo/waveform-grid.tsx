"use client";
import {useEffect,useRef,useState,type ReactNode} from "react";

type Layout={order:string[];hidden:string[]};
export type WaveformItem={id:string;title:string;available?:boolean;render:()=>ReactNode};
const empty:Layout={order:[],hidden:[]};
const strings=(value:unknown):string[]=>Array.isArray(value)?[...new Set(value.filter((v):v is string=>typeof v==='string'))]:[];

/** Display preferences only. Hiding/unmounting a plot never changes acquisition. */
export default function WaveformGrid({storageKey,items,children,label}:{storageKey:string;items:WaveformItem[];children?:ReactNode;label:string}) {
 const [layout,setLayout]=useState<Layout>(empty),[loaded,setLoaded]=useState(false);
 const [dragging,setDragging]=useState<string|null>(null),[over,setOver]=useState<string|null>(null);
 const drag=useRef<string|null>(null);
 useEffect(()=>{try{const raw=JSON.parse(localStorage.getItem(storageKey)??'null');if(raw&&typeof raw==='object')setLayout({order:strings(raw.order),hidden:strings(raw.hidden)});}catch{/* unavailable or old storage */}setLoaded(true);},[storageKey]);
 useEffect(()=>{if(loaded)try{localStorage.setItem(storageKey,JSON.stringify(layout));}catch{/* layout still works for this visit */}},[layout,loaded,storageKey]);
 const order=[...new Set([...layout.order,...items.map(i=>i.id)])];
 const available=items.filter(i=>i.available!==false).sort((a,b)=>order.indexOf(a.id)-order.indexOf(b.id));
 const visible=available.filter(i=>!layout.hidden.includes(i.id));
 function move(from:string,to:string){if(from===to)return;setLayout(current=>{const next=[...new Set([...current.order,...items.map(i=>i.id)])];const a=next.indexOf(from),b=next.indexOf(to);if(a<0||b<0)return current;next.splice(a,1);next.splice(b,0,from);return {...current,order:next};});}
 function toggle(id:string){setLayout(current=>({...current,hidden:current.hidden.includes(id)?current.hidden.filter(x=>x!==id):[...current.hidden,id]}));}
 function endDrag(){drag.current=null;setDragging(null);setOver(null);}
 return <div className="exo-waveform-layout" aria-label={label}>
  <details className="exo-scope-settings exo-waveform-manager"><summary>图表管理 · 显示 {visible.length} / {available.length}</summary>
   <p>拖动图表左上角手柄调整顺序，也可使用上移、下移。隐藏不影响采集和记录。</p>
   <div className="exo-waveform-options">{available.map(item=><label key={item.id}><input type="checkbox" checked={!layout.hidden.includes(item.id)} onChange={()=>toggle(item.id)}/>{item.title}</label>)}</div>
   <button type="button" className="exo-button ghost" onClick={()=>setLayout(current=>({...current,hidden:[]}))}>显示全部图表</button>
   <button type="button" className="exo-button ghost" onClick={()=>setLayout(empty)}>恢复默认布局</button>
  </details>
  {!visible.length&&<p role="status">图表已全部隐藏，可在“图表管理”中恢复。采集和记录不受影响。</p>}
  <div className="exo-scope-grid">
   {visible.map((item,index)=><section key={item.id} data-waveform-id={item.id}
    className={`exo-waveform-window${dragging===item.id?' dragging':''}${over===item.id&&dragging!==item.id?' drop-target':''}`}
    onDragOver={e=>{if(drag.current){e.preventDefault();e.dataTransfer.dropEffect='move';setOver(item.id);}}}
    onDrop={e=>{if(drag.current){e.preventDefault();move(drag.current,item.id);}endDrag();}}>
    <div className="exo-waveform-actions">
     <button type="button" className="exo-waveform-handle" draggable aria-label={`拖动排序：${item.title}`} title="拖动调整顺序；也可使用旁边的上移、下移按钮"
      onDragStart={e=>{drag.current=item.id;setDragging(item.id);e.dataTransfer.effectAllowed='move';e.dataTransfer.setData('text/plain',item.id);}}
      onDragEnd={endDrag}>⠿ 拖动排序</button>
     <button type="button" disabled={index===0} aria-label={`上移${item.title}`} onClick={()=>move(item.id,visible[index-1].id)}>↑</button>
     <button type="button" disabled={index===visible.length-1} aria-label={`下移${item.title}`} onClick={()=>move(item.id,visible[index+1].id)}>↓</button>
     <button type="button" aria-label={`隐藏${item.title}`} onClick={()=>toggle(item.id)}>隐藏</button>
    </div>
    {item.render()}
   </section>)}
   {children}
  </div>
 </div>;
}
