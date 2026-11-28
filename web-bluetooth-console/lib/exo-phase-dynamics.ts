/** Same-sample dynamic state, independent of optional detailed trace pages. */
export const EVIDENCE_MODES=['尚未定相','事件驱动','已标定几何更新','几何暂缺，事件维持'];
export type PhaseDynamics={flags:number;frequencyHz:number|null;frequencyRateHzS:number|null;uncertaintyPercent:number|null;
 state:number;mode:number;referenceValid:boolean;cycleWait:boolean;softTimeout:boolean};
export type PhaseDynamicsPair=[PhaseDynamics|null,PhaseDynamics|null];
export type PhaseDynamicsPacket={kind:'phaseDynamics';schemaVersion:1;packetType:11;raw:Uint8Array<ArrayBuffer>;
 streamSequence:number;sampleSequence:number;timestampMs:number;side:number;dynamics:PhaseDynamics};
export function validatePhaseDynamics(d:unknown):asserts d is PhaseDynamics {
 if(!d||typeof d!=='object')throw new Error('动态状态格式错误');
 const s=d as PhaseDynamics;
 if(!Number.isInteger(s.flags)||s.flags<0||s.flags>15||!Number.isInteger(s.state)||s.state<0||s.state>4||
   !Number.isInteger(s.mode)||s.mode<0||s.mode>3||[s.referenceValid,s.cycleWait,s.softTimeout].some(x=>typeof x!=='boolean'))throw new Error('动态状态标志错误');
 const available=Boolean(s.flags&1),rate=Boolean(s.flags&2);
 const range=(x:unknown,a:number,b:number)=>typeof x==='number'&&Number.isFinite(x)&&x>=a&&x<=b;
 if(available?(!range(s.frequencyHz,.333,3)||!range(s.uncertaintyPercent,0,50)||s.mode===0):(s.frequencyHz!==null||s.uncertaintyPercent!==null||s.mode!==0))throw new Error('动态估计数值错误');
 if(rate?(!available||!range(s.frequencyRateHzS,-32,32)):s.frequencyRateHzS!==null)throw new Error('动态变化率错误');
 if(s.referenceValid&&!available)throw new Error('无动态估计不能声称参考有效');
}
export function validatePhaseDynamicsPair(d:unknown):asserts d is PhaseDynamicsPair {
 if(!Array.isArray(d)||d.length!==2)throw new Error('左右动态状态格式错误');
 for(const s of d)if(s!==null)validatePhaseDynamics(s);
}
export function parsePhaseDynamics(raw:Uint8Array<ArrayBuffer>):PhaseDynamicsPacket {
 if(raw.length!==20||raw[0]!==1||raw[1]!==11||raw[2]>1)throw new Error('动态状态包格式错误');
 const v=new DataView(raw.buffer,raw.byteOffset,raw.byteLength),f=v.getUint16(14,true),rate=v.getInt16(16,true),state=raw[19];
 const dynamics:PhaseDynamics={flags:raw[3],frequencyHz:f===65535?null:f/1000,frequencyRateHzS:rate===-32768?null:rate/1000,
  uncertaintyPercent:raw[18]===255?null:raw[18]/5,state:state&7,mode:(state>>3)&3,referenceValid:Boolean(state&32),cycleWait:Boolean(state&64),softTimeout:Boolean(state&128)};
 validatePhaseDynamics(dynamics);
 const streamSequence=v.getUint16(4,true),sampleSequence=v.getUint32(6,true);
 if(!streamSequence||!sampleSequence)throw new Error('动态状态序号错误');
 return {kind:'phaseDynamics',schemaVersion:1,packetType:11,raw,streamSequence,sampleSequence,timestampMs:v.getUint32(10,true),side:raw[2],dynamics};
}
