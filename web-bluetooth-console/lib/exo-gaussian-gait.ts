/** Port of Downloads/double_gaussian_hip_assist.m. Synthetic reference only. */
import {gaussianComponents,type GaussianDraft} from './exo-gaussian-tuning.ts';
export const GAIT_FIELDS = [
 ['offset','相位偏差（百分点，正为超前）',-50,50,.1],['rate','输入相位推进倍率',.7,1.3,.01],
 ['valley','伸髋谷相位（%）',40,75,.1],['periodVariation','周期间时长变化（%）',0,30,.1],
 ['amplitudeVariation','周期间摆幅变化（%）',0,30,.1],['amplitude','名义髋角幅度（°）',0,45,.1],
 ['mean','髋角中值（°）',-20,40,.1],['period','名义周期（s）',.4,3,.01],['cycles','参考步态周期数',1,30,1],
] as const;
export type GaitParameters=Record<typeof GAIT_FIELDS[number][0],number>;
export const gaitDefaults=():GaitParameters=>({offset:0,rate:1,valley:58,periodVariation:12,amplitudeVariation:10,amplitude:20,mean:10,period:1.2,cycles:8});
export function validGait(p:GaitParameters){return GAIT_FIELDS.every(([k,,lo,hi])=>Number.isFinite(p[k])&&p[k]>=lo&&p[k]<=hi)&&Number.isInteger(p.cycles);}
export function gaitTimeline(p:GaitParameters){
 if(!validGait(p))throw new Error('参考步态参数无效');
 const periods=[0,.6,-.4,1,-.7,.3,-1,.2],peaks=[0,.7,-.3,1,-.6,.4,-1,-.2],valleys=[0,-.5,.8,-.2,1,-.7,.3,-1];
 const durations=Array.from({length:p.cycles},(_,i)=>p.period*(1+p.periodVariation/100*periods[i%8]));
 const bounds=[0];durations.forEach(d=>bounds.push(bounds.at(-1)!+d));
 return {durations,bounds,total:bounds.at(-1)!,peaks:Array.from({length:p.cycles+1},(_,i)=>p.mean+p.amplitude*(1+p.amplitudeVariation/100*peaks[i%8])),valleys:durations.map((_,i)=>p.mean-p.amplitude*(1+p.amplitudeVariation/100*valleys[i%8]))};
}
function bezier(u:number,h:number,a:number,b:number,v0:number,v1:number){
 const c=[a,a+h*v0/5,a+2*h*v0/5,b-2*h*v1/5,b-h*v1/5,b],v=1-u;
 const q=c[0]*v**5+5*c[1]*u*v**4+10*c[2]*u**2*v**3+10*c[3]*u**3*v**2+5*c[4]*u**4*v+c[5]*u**5;
 const d=c.slice(1).map((x,i)=>x-c[i]);
 return {angle:q,velocity:5/h*(d[0]*v**4+4*d[1]*u*v**3+6*d[2]*u**2*v**2+4*d[3]*u**3*v+d[4]*u**4)};
}
const wrap=(x:number)=>((x%1)+1)%1;
export function gaitAt(time:number,p:GaitParameters,d:GaussianDraft,side:'left'|'right',tl=gaitTimeline(p)){
 const t=Math.max(0,Math.min(tl.total,time));
 let i=tl.durations.length-1;for(let j=0;j<tl.durations.length;j++)if(t<tl.bounds[j+1]){i=j;break;}
 const T=tl.durations[i],phi=Math.min(1,(t-tl.bounds[i])/T),r=p.valley/100,b=.85;
 const valley=tl.valleys[i],start=tl.peaks[i],end=tl.peaks[i+1],transition=valley+.85*(end-valley);
 const v=Math.min((transition-valley)/(T*(b-r)),(end-transition)/(T*(1-b)));
 const stage=phi<r?0:phi<b?1:2;
 const q=stage===0?bezier(phi/r,T*r,start,valley,0,0):stage===1?bezier((phi-r)/(b-r),T*(b-r),valley,transition,0,v):bezier((phi-b)/(1-b),T*(1-b),transition,end,v,0);
 const reference=wrap(i+phi),input=wrap(p.rate*(i+phi)+p.offset/100);
 return {time:t,cycle:i+1,period:T,localPhase:phi,stage,...q,reference:100*reference,input:100*input,
  referenceTorque:gaussianComponents(d,side,reference*100)?.total??NaN,inputTorque:gaussianComponents(d,side,input*100)?.total??NaN,
  error:100*(wrap(input-reference+.5)-.5),drift:100*(p.rate-1)*(i+phi)+p.offset};
}
export function gaitSeries(p:GaitParameters,d:GaussianDraft,side:'left'|'right',resolution=150){
 const tl=gaitTimeline(p),rows=[];for(let i=0;i<p.cycles;i++)for(let j=0;j<resolution;j++)rows.push(gaitAt(tl.bounds[i]+tl.durations[i]*j/resolution,p,d,side,tl));
 rows.push(gaitAt(tl.total,p,d,side,tl));return {tl,rows};
}
export function gaitCSV(p:GaitParameters,d:GaussianDraft,side:'left'|'right'){
 const {rows}=gaitSeries(p,d,side,1000),keys=Object.keys(rows[0]) as (keyof typeof rows[0])[];
 return 'source,side,kernel,'+keys.join(',')+'\n'+rows.map(r=>['synthetic',side,d.kernel,...keys.map(k=>r[k])].join(',')).join('\n')+'\n';
}
