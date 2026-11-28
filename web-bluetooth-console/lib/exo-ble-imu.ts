import type {BoardSensorResponse} from './exo-ble-protocol.ts';
import {attitudeAxisValue,validEuler} from './exo-attitude.ts';
/** Existing GET_BOARD_SENSOR has no device sample identity or source timestamp.
 * These are independent read transactions, NEVER a control-frame IMU snapshot. */
export type BleImuReading={schema:1;requestStartedMs:number;receivedMs:number;ageMs:number;valid:boolean;configured:boolean;values:[number,number,number]} &
 ({page:1|2|3}|{page:0;gyroCalibrated:boolean;magFused:boolean});
export function validateBleImuReadings(value:unknown):asserts value is BleImuReading[] {
 if(!Array.isArray(value)||value.length>16)throw Error('IMU 读取记录长度无效');
 for(const r of value){
  if(!r||r.schema!==1||![0,1,2,3].includes(r.page)||!Number.isSafeInteger(r.requestStartedMs)||!Number.isSafeInteger(r.receivedMs)||r.requestStartedMs<0||r.receivedMs<r.requestStartedMs||!Number.isInteger(r.ageMs)||r.ageMs<0||r.ageMs>65535||typeof r.valid!=='boolean'||typeof r.configured!=='boolean'||!Array.isArray(r.values)||r.values.length!==3||!r.values.every((v:unknown)=>typeof v==='number'&&Number.isFinite(v))||(r.valid&&(!r.configured||r.ageMs>=250)))throw Error('IMU 读取记录无效');
  if(r.page===0&&(typeof r.gyroCalibrated!=='boolean'||typeof r.magFused!=='boolean'||!validEuler(r.values)))throw Error('IMU 姿态记录无效');
 }
}
export function usableBleImu(r:BleImuReading):boolean{return r.valid&&r.configured&&r.ageMs<250&&r.receivedMs-r.requestStartedMs<=500&&(r.page!==0||r.gyroCalibrated);}
/** At most 8 Hz; reserve >=50ms after each response for other BLE work. */
export function attitudePollDelay(elapsedMs:number):number {return Math.max(50,125-Math.max(0,elapsedMs));}
export async function readBleImuCycle(read:(page:number)=>Promise<BoardSensorResponse>,alive:()=>boolean,accept:(r:BleImuReading)=>void,clock:()=>number=Date.now){
 for(const page of [0] as const){
  if(!alive())return;
  const requestStartedMs=clock(),response=await read(page),receivedMs=clock();
  if(!alive())return;
  if(response.page!==page)throw Error('IMU 响应页不匹配');
  const r:BleImuReading={schema:1,page,gyroCalibrated:response.gyroCalibrated,magFused:response.magFused,requestStartedMs,receivedMs,ageMs:response.ageMs,valid:response.valid,configured:response.configured,values:[...response.values]};
  validateBleImuReadings([r]);accept(r);
 }
}

export type BleImuHostRow={webSession:number;streamSequence:number;receivedIsoTime:string;imuReadings?:BleImuReading[]};
export function bleImuWindow(rows:readonly BleImuHostRow[],page:number,seconds:number){
 const last=rows.at(-1),all=rows.flatMap(s=>(s.imuReadings??[]).map(r=>({r,session:s.webSession,stream:s.streamSequence})));
 const end=Math.max(Date.parse(last?.receivedIsoTime??'')||0,...all.map(p=>p.r.receivedMs));
 const seen=new Set<string>();
 return all.filter(p=>p.r.page===page).filter(p=>{const key=`${p.session}:${p.stream}:${p.r.page}:${p.r.requestStartedMs}:${p.r.receivedMs}`;if(seen.has(key))return false;seen.add(key);return p.r.receivedMs>=end-seconds*1000;})
  .map(p=>({...p,seconds:(p.r.receivedMs-end)/1000,valid:usableBleImu(p.r)}));
}
export function bleImuPaths(points:ReturnType<typeof bleImuWindow>,axis:number,seconds:number,range:[number,number]):string[]{
 const paths:string[]=[];let path='',previous:typeof points[number]|undefined;
 for(const p of points){
  const value=p.r.page===0?attitudeAxisValue(p.r.values,axis):p.r.values[axis];
  const attitudeBreak=p.r.page===0&&previous?.r.page===0&&Math.abs(p.r.values[axis]-previous.r.values[axis])>180;
  const gap=value===null||attitudeBreak||!p.valid||!previous?.valid||p.session!==previous.session||p.stream!==previous.stream||p.r.receivedMs<=previous.r.receivedMs||p.r.receivedMs-previous.r.receivedMs>1500;
  if(gap&&path){paths.push(path);path='';}
  if(p.valid&&value!==null){const x=48+(p.seconds+seconds)/seconds*584,y=190-(value-range[0])/(range[1]-range[0])*170;path+=`${path?'L':'M'}${x.toFixed(2)},${Math.max(20,Math.min(190,y)).toFixed(2)} `;}
  previous=p;
 }
 if(path)paths.push(path);return paths;
}
