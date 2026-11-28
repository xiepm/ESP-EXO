/** Complete per-side priority packets. Never assemble from adjacent samples. */
export type ResetSummary={flags:number;resetMs:number;count:number;estimatorReasons:number;observationReasons:number};
export type AfoSummary={flags:number;outputMs:number;referencePercent:number|null;frequencyHz:number|null;sampleAgeMs:number|null;state:number;windowFlags:number};
export type ResetPair=[ResetSummary|null,ResetSummary|null];
export type AfoSummaryPair=[AfoSummary|null,AfoSummary|null];
type Header={schemaVersion:1;raw:Uint8Array<ArrayBuffer>;side:number;streamSequence:number;sampleSequence:number};
export type PrioritySummaryPacket=Header&({kind:'resetSummary';packetType:14;summary:ResetSummary}|{kind:'afoSummary';packetType:15;summary:AfoSummary});
const integer=(x:unknown,max:number)=>typeof x==='number'&&Number.isInteger(x)&&x>=0&&x<=max;
export function validateResetSummary(value:unknown):asserts value is ResetSummary {
 if(!value||typeof value!=='object')throw new Error('复位摘要格式错误');
 const d=value as ResetSummary;
 if(!integer(d.flags,255)||!integer(d.resetMs,0xffffffff)||!integer(d.count,65535)||!integer(d.estimatorReasons,255)||!integer(d.observationReasons,0xffffff)||
  (Boolean(d.flags&64)!==Boolean(d.count))||Boolean(d.flags&128)!==(d.count===65535)||
  (!(d.flags&64)&&(d.flags||d.resetMs||d.estimatorReasons||d.observationReasons)))throw new Error('复位摘要字段错误');
}
export function validateAfoSummary(value:unknown):asserts value is AfoSummary {
 if(!value||typeof value!=='object')throw new Error('AFO 摘要格式错误');
 const d=value as AfoSummary,range=(x:unknown,a:number,b:number)=>typeof x==='number'&&Number.isFinite(x)&&x>=a&&x<=b;
 if(!integer(d.flags,127)||!integer(d.outputMs,0xffffffff)||!integer(d.state,4)||!integer(d.windowFlags,31)||
  (d.sampleAgeMs!==null&&(!integer(d.sampleAgeMs,1016)||d.sampleAgeMs%4!==0))||
  ((d.flags&32)?(!range(d.referencePercent,0,99.99)||(d.flags&63)!==63||d.state!==2):d.referencePercent!==null)||
  ((d.flags&15)===15?!range(d.frequencyHz,.001,65.534):d.frequencyHz!==null)||
  ((d.flags&16)&&((d.flags&15)!==15||d.state!==2)))throw new Error('AFO 摘要字段错误');
}
export function validatePriorityPair(value:unknown,kind:'reset'|'afo'):asserts value is ResetPair|AfoSummaryPair {
 if(!Array.isArray(value)||value.length!==2)throw new Error('优先摘要左右格式错误');
 for(const d of value)if(d!==null){if(kind==='reset')validateResetSummary(d);else validateAfoSummary(d);}
}
export function parsePrioritySummary(raw:Uint8Array<ArrayBuffer>):PrioritySummaryPacket {
 if(raw.length!==20||raw[0]!==1||![14,15].includes(raw[1])||raw[2]>1)throw new Error('优先摘要包格式错误');
 const v=new DataView(raw.buffer,raw.byteOffset,raw.byteLength),h={schemaVersion:1 as const,raw,side:raw[2],streamSequence:v.getUint16(4,true),sampleSequence:v.getUint32(6,true)};
 if(!h.streamSequence||!h.sampleSequence)throw new Error('优先摘要序号错误');
 if(raw[1]===14) {
  const summary={flags:raw[3],resetMs:v.getUint32(10,true),count:v.getUint16(14,true),estimatorReasons:raw[16],observationReasons:raw[17]|(raw[18]<<8)|(raw[19]<<16)};
  validateResetSummary(summary);return {...h,kind:'resetSummary',packetType:14,summary};
 }
 const phase=v.getUint16(14,true),freq=v.getUint16(16,true);
 const summary={flags:raw[3],outputMs:v.getUint32(10,true),referencePercent:phase===65535?null:phase/100,frequencyHz:freq===65535?null:freq/1000,sampleAgeMs:raw[18]===255?null:raw[18]*4,state:raw[19]&7,windowFlags:raw[19]>>3};
 validateAfoSummary(summary);return {...h,kind:'afoSummary',packetType:15,summary};
}
