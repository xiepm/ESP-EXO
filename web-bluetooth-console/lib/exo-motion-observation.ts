import type { MotionObservationResponse } from './exo-ble-protocol.ts';
const u32=(w:readonly number[],i=0)=>w[i]+w[i+1]*65536;
const unit=(n:number)=>n===65535?null:n/10000;
const signed=(n:number,scale:number)=>n===32768?null:(n>=32768?n-65536:n)/scale;
export function observationRequest(page:number,token=0):Uint8Array<ArrayBuffer> {
  if(!Number.isInteger(page)||page<0||page>14||!Number.isInteger(token)||token<0||token>65535||((page===0)!==(token===0)))
    throw new Error('第一层快照页码或令牌无效');
  return Uint8Array.of(1,page,token&255,token>>8);
}
export function assembleMotionObservation(pages:readonly MotionObservationResponse[],readHostTime=new Date().toISOString()) {
  const first=pages[0];
  if(!first||first.page!==0||![1,2].includes(first.words[0])||first.token===0)throw new Error('第一层快照版本或起始页无效');
  const state=first.words[1];
  if(state>2||pages.length!==(state===2?15:1)||pages.some((p,i)=>p.page!==i||p.token!==first.token||p.words.length!==6))
    throw new Error('第一层快照不完整或令牌不一致，请重新读取');
  const side=state===2?[0,1].map(index=>{
    const w=pages.slice(1+7*index,8+7*index).map(p=>p.words);
    const phase=(part:number)=>({phase:unit(w[part][0]),quality:unit(w[part][1]),periodMs:w[part][2],
      ageMs:w[part][3],valid:!!(w[part][4]&1),observedMs:u32(w[6],part?4:2)});
    const ef=w[3][0];
    const eventId=w[3].slice(1,5).reduce((n,x,i)=>n+(BigInt(x)<<BigInt(16*i)),BigInt(0)).toString();
    return {phaseTime:phase(0),phaseGeometry:phase(1),velocityQuality:unit(w[0][5]),
      newSample:!!(w[0][4]&2),rejectionFlags:w[1][5]+65536*w[2][0],
      sourceEpoch:u32(w[2],1),sourceCount:u32(w[2],3),sourceTimeMs:u32(w[6]),
      event:{kind:ef&3,candidate:!!(ef&4),confirmed:!!(ef&8),accepted:!!(ef&16),
        usedForCalibration:!!(ef&32),completeCycle:!!(ef&64),id:eventId,rejectionFlags:w[3][5],
        occurredMs:u32(w[4]),confirmedMs:u32(w[4],2),periodMs:w[4][4],reversalDeg:signed(w[4][5],100)},
      cross:{available:!!(w[5][0]&1),periodAvailable:!!(w[5][0]&2),eventAvailable:!!(w[5][0]&4),
        ownQuality:unit(w[5][1]),contralateralQuality:unit(w[5][2]),combinedQuality:unit(w[5][3]),
        periodRatio:(w[5][0]&2)&&w[5][4]!==65535?w[5][4]/1000:null,eventSeparation:w[5][0]&4?signed(w[5][5],10000):null}};
  }):[];
  return {schema:first.words[0],state,token:first.token,sequence:u32(first.words,2),capturedMs:u32(first.words,4),readHostTime,side};
}
export type MotionObservation=ReturnType<typeof assembleMotionObservation>;
export type ObservationAvailability='unread'|'unsupported'|'disabled'|'waiting'|'ready';
const reasons=['输入无效','重复样本','源签名变化','反馈过期','坐标代次变化','速度未硬件标定',
  '速度不一致','相图半径异常','几何相位反向','事件与几何相位不一致','历史不足','尚无周期',
  '反馈间断','角度跳变','LUT 不受支持','事件超时','电机速度不可用'];
export const observationReasons=(flags:number)=>reasons.filter((_,i)=>(flags&(2**i))!==0);

/** The normal gait UI consumes only A/B phase estimates, not diagnostic detail. */
export function assemblePhaseEstimates(pages:readonly MotionObservationResponse[]) {
  const first=pages[0],expected=[0,1,2,8,9];
  if(!first||first.page!==0||![1,2].includes(first.words[0])||first.token===0)throw new Error('相位快照起始页无效');
  const state=first.words[1];
  if(state>2||pages.length!==(state===2?5:1)||pages.some((p,i)=>p.page!==expected[i]||p.token!==first.token||p.words.length!==6))
    throw new Error('相位快照不完整或令牌不一致');
  const phase=(p:MotionObservationResponse)=>p.words[4]&1&&p.words[0]!==65535?p.words[0]/100:null;
  return {observationSchema:first.words[0],state,sequence:u32(first.words,2),capturedMs:u32(first.words,4),
    side:state===2?[0,1].map(i=>({time:phase(pages[1+2*i]),geometry:phase(pages[2+2*i])})):[]};
}
export type PhaseEstimates=ReturnType<typeof assemblePhaseEstimates>;
