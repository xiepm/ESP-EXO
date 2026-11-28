/** One same-sample priority packet; no fallback to another frame. */
export type PhaseCore={flags:number;leftPhasePercent:number|null;rightPhasePercent:number|null};
export type PhaseCorePacket={kind:'phaseCore';schemaVersion:1;packetType:10;raw:Uint8Array<ArrayBuffer>;
 streamSequence:number;sampleSequence:number;timestampMs:number;activationEpochLow16:number;core:PhaseCore};
export function validatePhaseCore(value:unknown):asserts value is PhaseCore {
 if(!value||typeof value!=='object')throw new Error('核心相位格式错误');
 const c=value as PhaseCore;
 if(!Number.isInteger(c.flags)||c.flags<0||c.flags>63)throw new Error('核心相位标志错误');
 for(const [i,p] of [c.leftPhasePercent,c.rightPhasePercent].entries()) {
  const known=Boolean(c.flags&(1<<i)),valid=Boolean(c.flags&(1<<(i+4))),permit=Boolean(c.flags&(1<<(i+2)));
  if(known?(typeof p!=='number'||!Number.isFinite(p)||p<0||p>=100):p!==null)throw new Error('核心相位值与标志不符');
  if((valid&&!known)||(permit&&!valid))throw new Error('无效参考不能获得许可');
 }
}
export function parsePhaseCore(raw:Uint8Array<ArrayBuffer>):PhaseCorePacket {
 if(raw.length!==20||raw[0]!==1||raw[1]!==10||raw[3]!==0)throw new Error('核心相位包格式错误');
 const v=new DataView(raw.buffer,raw.byteOffset,raw.byteLength),streamSequence=v.getUint16(4,true),sampleSequence=v.getUint32(6,true);
 const left=v.getUint16(14,true),right=v.getUint16(16,true);
 const core={flags:raw[2],leftPhasePercent:left===65535?null:left/100,rightPhasePercent:right===65535?null:right/100};
 validatePhaseCore(core);if(!streamSequence||!sampleSequence)throw new Error('核心相位序号错误');
 return {kind:'phaseCore',schemaVersion:1,packetType:10,raw,streamSequence,sampleSequence,
  timestampMs:v.getUint32(10,true),activationEpochLow16:v.getUint16(18,true),core};
}
