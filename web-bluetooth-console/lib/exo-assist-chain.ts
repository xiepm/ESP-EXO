import type { AssistChainResponse } from './exo-ble-protocol.ts';
export type AssistChain = {
  side:number;token:number;deviceTimeMs:number;sequence:number;readHostTime:string;
  sourceAgeMs:number;flags:number;motionState:number;rejectReason:number;
  predictionQuality:number|null;waitingQuality:number|null;phaseQuality:number|null;
  predictionError:number|null;periodMs:number;eventAgeMs:number;
  startupGain:number;phaseGain:number;motionGain:number;totalGain:number;
  rawNm:number;startupNm:number;qualityNm:number;motionNm:number;directionNm:number;limitedNm:number;
  faults:number;lockReasons:number;suggestionNm:number|null;appliedNm:number|null;finalNm:number|null;permit:number;
};
export const motionStateNames=['静止','正在建立周期','正在跟踪','跟踪丢失','无有效数据'];
export const supportsAssistChain=(info?:{firmware:readonly number[]}|null)=>['0.11.30','0.11.31','0.11.32','0.11.33','0.11.34','0.11.35','0.11.36','0.11.37', '0.11.38', '0.11.39', '0.11.40', '0.11.41', '0.11.42', '0.11.43', '0.11.44', '0.11.45', '0.11.46', '0.11.47', '0.11.48'].includes(info?.firmware.join('.')??'');
export function chainRequest(side:number,page:number,token=0):Uint8Array<ArrayBuffer> {
  if(![0,1].includes(side)||!Number.isInteger(page)||page<0||page>4||!Number.isInteger(token)||token<0||token>65535||((page===0)!==(token===0)))throw new Error('无效链路读取请求');
  return Uint8Array.of(side,page,token&255,token>>>8);
}
export function assembleAssistChain(pages:readonly AssistChainResponse[],readHostTime=new Date().toISOString()):AssistChain {
  if(pages.length!==5)throw new Error('助力链路快照不完整');
  const {side,token}=pages[0];
  if(pages.some((p,i)=>p.side!==side||p.token!==token||p.page!==i||p.words.length!==6))throw new Error('助力链路快照跨周期或页序错误');
  const [a,b,c,d,e]=pages.map(p=>p.words);
  const unit=(v:number)=>v===65535?null:v/10000;
  const torque=(v:number)=>v===32768?null:(v>=32768?v-65536:v)/1000;
  // Intermediate stages are always finite; unavailable final values stay null.
  if([...c.slice(4),...d.slice(0,4)].some(v=>v===32768))throw new Error('助力计算链路含无效中间值');
  return {side,token,deviceTimeMs:(a[0]+a[1]*65536)>>>0,sourceAgeMs:a[2],flags:a[3],motionState:a[4],rejectReason:a[5],
    predictionQuality:unit(b[0]),waitingQuality:unit(b[1]),phaseQuality:unit(b[2]),predictionError:unit(b[3]),periodMs:b[4],eventAgeMs:b[5],
    startupGain:c[0]/10000,phaseGain:c[1]/10000,motionGain:c[2]/10000,totalGain:c[3]/10000,
    rawNm:torque(c[4])!,startupNm:torque(c[5])!,qualityNm:torque(d[0])!,motionNm:torque(d[1])!,directionNm:torque(d[2])!,limitedNm:torque(d[3])!,
    faults:d[4],lockReasons:d[5],suggestionNm:torque(e[0]),appliedNm:torque(e[1]),finalNm:torque(e[2]),sequence:(e[3]+e[4]*65536)>>>0,permit:e[5],readHostTime};
}
export function chainReasons(c:AssistChain):string[] {
  const reasons:string[]=[];
  if(!(c.flags&512))return ['当前没有共享步态计算快照'];
  if(!(c.flags&1))reasons.push('髋角数据无效或过期');
  if(!(c.flags&4))reasons.push('控制输入未通过检查');
  if(!(c.flags&2))reasons.push(c.motionState===0?'静止，相位不适用':'等待有效相位');
  if(c.faults&16)reasons.push('未启动或已停止');
  if(c.faults&32)reasons.push('故障锁存，需要重新授权');
  if(c.faults&4)reasons.push('超出角度或速度工作范围');
  if(c.faults&2)reasons.push('控制时间异常');
  if(c.faults&64)reasons.push('助力配置异常');
  if(!(c.flags&8)&&(c.flags&2))reasons.push('助力事件观察尚未就绪');
  if(!c.faults&&c.phaseGain<.999&&c.phaseQuality!==null&&c.phaseQuality<.999)reasons.push(c.waitingQuality!==null&&c.predictionQuality!==null&&c.waitingQuality<c.predictionQuality?'等待下一峰值，质量降低':'周期预测误差，质量降低');
  if(!c.faults&&c.startupGain<.999)reasons.push('启动渐入或本侧关闭');
  if(!c.faults&&c.motionGain<.999)reasons.push('运动幅度或速度限制');
  if(!c.faults&&!(c.flags&16)&&Math.abs(c.motionNm)>0)reasons.push('方向条件未满足');
  if(Math.abs(c.limitedNm-c.directionNm)>.001)reasons.push('力矩、功率或变化率限幅');
  if(!(c.flags&64))reasons.push('最终输出门关闭');
  else if(!(c.flags&128))reasons.push('最终助力未接纳（含影子模式）');
  if(!(c.flags&32))reasons.push('本侧命令未确认发送');
  return reasons.length?reasons:['未触发降额或阻断'];
}
