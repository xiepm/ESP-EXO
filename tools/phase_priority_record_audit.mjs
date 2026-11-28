import {readFileSync,writeFileSync} from 'node:fs';
import {parseRecordingPlayback} from '../web-bluetooth-console/lib/exo-recording-playback.ts';
const [file,output]=process.argv.slice(2);
if(!file||!output)throw new Error('usage: node tools/phase_priority_record_audit.mjs recording.csv output.json');
const p=parseRecordingPlayback(readFileSync(file,'utf8'),file);
const samples=p.segments.flatMap(s=>s.samples),base=samples[0].timestampMs;
const seconds=s=>((s.timestampMs-base)>>>0)/1000;
const sides=['left','right'].map((side,i)=>{
 const resets=[],seen=new Set();
 for(const s of samples){const r=s.resetSummary?.[i];if(!r||!(r.flags&64))continue;
  const key=`${s.webSession}:${s.streamSequence}:${r.count}:${r.resetMs}`;if(seen.has(key))continue;seen.add(key);
  resets.push({...r,seconds:((r.resetMs-base)>>>0)/1000,firstReceivedSeconds:seconds(s)});
 }
 const intervals=field=>{const runs=[];let start=null;for(let n=0;n<=samples.length;n++){
  if(n<samples.length&&samples[n][field]===null){start??=n;}else if(start!==null){runs.push({from:seconds(samples[start]),through:seconds(samples[n-1]),frames:n-start});start=null;}
 }return runs;};
 return {side,resets,resetSummaries:samples.filter(s=>s.resetSummary?.[i]).length,afoSummaries:samples.filter(s=>s.afoSummary?.[i]).length,
  afoReferenceValid:samples.filter(s=>s.afoSummary?.[i]?.referencePercent!=null).length,
  afoStates:Object.fromEntries([0,1,2,3,4].map(state=>[state,samples.filter(s=>s.afoSummary?.[i]?.state===state).length])),
  fullTrace:samples.filter(s=>s.phaseTraceWords?.[i]).length,missingTime:intervals(side+'TimePhasePercent'),missingFinal:intervals(side+'PhasePercent')};
});
const result={source:file,frames:samples.length,duration:seconds(samples.at(-1)),segments:p.segments.length,
 core:samples.filter(s=>s.phaseCore&&!s.phaseCoreConflict).length,
 sequenceGaps:samples.slice(1).filter((s,i)=>((s.sampleSequence-samples[i].sampleSequence)>>>0)!==1).length,
 sides,screenWindow:samples.filter(s=>seconds(s)>=31.2&&seconds(s)<=31.72).map(s=>({seconds:seconds(s),sample:s.sampleSequence,A:s.leftTimePhasePercent,B:s.leftGeometryPhasePercent,internal:s.phaseCore?.leftPhasePercent,final:s.leftPhasePercent,dynamics:s.phaseDynamics?.[0],reset:s.resetSummary?.[0]}))};
writeFileSync(output,JSON.stringify(result,null,2)+'\n');console.log(JSON.stringify({frames:result.frames,core:result.core,sequenceGaps:result.sequenceGaps,sides:sides.map(s=>({side:s.side,resetSummaries:s.resetSummaries,afoSummaries:s.afoSummaries,resets:s.resets}))},null,2));
