/** Percentages are typical level-walking references, not measured foot contact.
 * Preserve old recordings' coordinate system; never relabel unknown firmware. */
export const IC_ESTIMATE_ORIGIN = 3;
export const GAIT_PHASE_REFERENCE = [
  {start:0,end:2,label:"初始接触附近"},
  {start:2,end:10,label:"承重响应"},
  {start:10,end:30,label:"支撑中期"},
  {start:30,end:50,label:"支撑末期"},
  {start:50,end:60,label:"预摆动"},
  {start:60,end:73,label:"摆动初期"},
  {start:73,end:87,label:"摆动中期"},
  {start:87,end:100,label:"摆动末期"},
] as const;
export function gaitOriginForFirmware(firmware: unknown): number {
  const version=Array.isArray(firmware)?firmware.join("."):firmware;
  if(version==="0.11.28" || version==="0.11.29" || version==="0.11.30" || version==="0.11.31" || version==="0.11.32" || version==="0.11.33" || version==="0.11.34" || version==="0.11.35" || version==="0.11.36" || version==="0.11.37" || version==="0.11.38" || version==="0.11.39" || version==="0.11.40" || version==="0.11.41" || version==="0.11.42" || version==="0.11.43" || version==="0.11.44" || version==="0.11.45" || version==="0.11.46" || version==="0.11.47" || version==="0.11.48")return IC_ESTIMATE_ORIGIN;
  if(typeof version==="string" && /^0\.(?:10\.\d+|11\.(?:[0-9]|1[0-9]|2[0-7]))$/.test(version))return 1;
  return 0;
}
export function gaitOriginForContext(context: unknown): number {
  if(typeof context!=="object" || context===null)return 0;
  if("gaitConvention" in context && typeof context.gaitConvention==="object" && context.gaitConvention!==null &&
      "origin" in context.gaitConvention && [0,1,2,3].includes(Number(context.gaitConvention.origin)))
    return Number(context.gaitConvention.origin);
  if("phaseEstimatorControl" in context && context.phaseEstimatorControl===true)return 1;
  if(!("info" in context))return 0;
  const info=context.info;
  return typeof info==="object" && info!==null && "firmware" in info?gaitOriginForFirmware(info.firmware):0;
}
export function gaitPhaseLabel(phase: number|null|undefined, origin: number): string {
  if(phase==null || !Number.isFinite(phase) || phase<0 || phase>=100)return "等待有效相位";
  if(origin!==IC_ESTIMATE_ORIGIN)return "髋角周期 · 未采用初始接触坐标";
  return `参考：${GAIT_PHASE_REFERENCE.find(s=>phase>=s.start && phase<s.end)!.label}`;
}
export function gaitConventionText(origin: number): string {
  if(origin===IC_ESTIMATE_ORIGIN)return "0% 为髋角推算的本侧初始接触，100% 为下一次接触；支撑约 0–60%，摆动约 60–100%。分期仅为平地行走参考，没有足底触地测量。";
  if(origin===1)return "髋角周期：0% 为本侧最大屈髋峰；保留原记录定义，不重标为触地实测。";
  return "相位基准未确认；不推断支撑/摆动分期。";
}
export const GAIT_QUALITY_NOTE="相位质量不是准确率或实测触地概率。0.11.30按周期预测和事件等待评分；旧版还混合幅度、运动与数据新鲜度。0 表示当前估计不可用或质量不足；缺失数据显示为 —。";
