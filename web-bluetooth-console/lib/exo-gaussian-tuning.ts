/** Curve design and versioned device payloads. Maximum uses the existing assist-limit command. */
export const GAUSSIAN_FIELDS = [
  ["extAmplitude", "伸髋幅值", "N·m", 0, 30, .01],
  ["flexAmplitude", "屈髋幅值", "N·m", 0, 30, .01],
  ["extCenter", "伸髋高斯中心", "%", 0, 100, .1],
  ["flexCenter", "屈髋高斯中心", "%", 0, 100, .1],
  ["extSigma", "伸髋宽度 σ", "%", 1, 30, .1],
  ["flexSigma", "屈髋宽度 σ", "%", 1, 30, .1],
] as const;
export type GaussianParameters = Record<typeof GAUSSIAN_FIELDS[number][0], number>;
export type GaussianDraft = { schema: 1; kernel: "matlab" | "firmware"; reverse: boolean; maximumNm?: number;
  left: GaussianParameters; right: GaussianParameters };
export const GAUSSIAN_STORAGE_KEY = "exo.gaussian-design.v1";
export function gaussianDefaults(): GaussianDraft {
  const leg = {extAmplitude:6, flexAmplitude:6, extCenter:20, flexCenter:70, extSigma:8, flexSigma:8};
  return {schema:1, kernel:"matlab", reverse:false, maximumNm:15, left:{...leg}, right:{...leg}};
}
export function validGaussianDraft(value: unknown): value is GaussianDraft {
  if (!value || typeof value !== "object") return false;
  const d = value as GaussianDraft;
  return d.schema === 1 && ["matlab", "firmware"].includes(d.kernel) && typeof d.reverse === "boolean" &&
    (d.maximumNm === undefined || (Number.isFinite(d.maximumNm) && d.maximumNm >= 0 && d.maximumNm <= 30)) &&
    (["left", "right"] as const).every(side => d[side] && GAUSSIAN_FIELDS.every(([key,, ,lo,hi]) =>
      Number.isFinite(d[side][key]) && d[side][key] >= lo && d[side][key] <= hi));
}
export function gaussianComponents(d: GaussianDraft, side: "left" | "right", phasePercent: number) {
  if (!validGaussianDraft(d) || !Number.isFinite(phasePercent)) return null;
  const p = d[side], direction = d.reverse ? -1 : 1;
  const g = (center: number, sigma: number) => {
    const delta = ((phasePercent - center + 50) % 100 + 100) % 100 - 50;
    return d.kernel === "matlab" ? Math.exp(-.5 * (delta / sigma) ** 2)
      : Math.exp((Math.cos(2 * Math.PI * delta / 100) - 1) / (2 * Math.PI * sigma / 100) ** 2);
  };
  const extension = -direction * p.extAmplitude * g(p.extCenter, p.extSigma);
  const flexion = direction * p.flexAmplitude * g(p.flexCenter, p.flexSigma);
  return {extension, flexion, total: extension + flexion};
}
/** Static level + cap illustration, excluding all dynamic gates/protection. */
export function gaussianLevelPreview(total: number, level: number, maximum: number): number | null {
  if (![total,level,maximum].every(Number.isFinite) || level < 0 || level > 100 || maximum < 0) return null;
  return Math.max(-maximum, Math.min(maximum, total)) * level / 100;
}
export function gaussianCSV(d: GaussianDraft): string {
  if (!validGaussianDraft(d)) throw new Error("曲线参数无效");
  const rows = ["kernel,phase_percent,left_extension_nm,left_flexion_nm,left_template_nm,right_extension_nm,right_flexion_nm,right_template_nm"];
  for (let i=0;i<=1000;i++) {
    const l=gaussianComponents(d,"left",i/10)!, r=gaussianComponents(d,"right",i/10)!;
    rows.push([d.kernel,i/10,l.extension,l.flexion,l.total,r.extension,r.flexion,r.total].join(","));
  }
  return rows.join("\n")+"\n";
}

export function supportsGaussianDevice(firmware:readonly number[]=[]):boolean{return ['0.11.45','0.11.46', '0.11.47', '0.11.48'].includes(firmware.join('.'));}
export const gaussianPeak=(d:GaussianDraft)=>Math.max(d.left.extAmplitude,d.left.flexAmplitude,d.right.extAmplitude,d.right.flexAmplitude);
/** Older stored drafts used their largest component as the implicit maximum. */
export const gaussianMaximum=(d:GaussianDraft)=>d.maximumNm??gaussianPeak(d);
export const validGaussianSettings=(d:GaussianDraft)=>validGaussianDraft(d)&&gaussianPeak(d)<=gaussianMaximum(d);
export function gaussianWithMaximum(d:GaussianDraft,maximumNm:number):GaussianDraft {
  const clamp=(p:GaussianParameters)=>({...p,extAmplitude:Math.min(p.extAmplitude,maximumNm),flexAmplitude:Math.min(p.flexAmplitude,maximumNm)});
  return {...d,maximumNm,...(Number.isFinite(maximumNm)&&maximumNm>=0&&maximumNm<=30?{left:clamp(d.left),right:clamp(d.right)}:{})};
}
export function gaussianSidePayload(d:GaussianDraft,side:0|1,token:number,cap:number):Uint8Array<ArrayBuffer>{
  if(!validGaussianSettings(d)||gaussianMaximum(d)>cap||Math.abs(gaussianMaximum(d)*1000-Math.round(gaussianMaximum(d)*1000))>1e-6||!Number.isInteger(token)||token<1||token>65535)throw new Error(`曲线超出设备范围（幅值上限 ${cap} N·m）或参数无效`);
  const leg=side===0?d.left:d.right,p=new Uint8Array(16),v=new DataView(p.buffer);
  p[0]=side;p[1]=(d.kernel==='matlab'?1:0)|(d.reverse?2:0);
  const values=[leg.extAmplitude*1000,leg.flexAmplitude*1000,leg.extCenter*100,leg.flexCenter*100,leg.extSigma*100,leg.flexSigma*100];
  if(values[4]<200||values[5]<200)throw new Error('设备 σ 最小为 2%，请调整曲线');
  values.forEach((x,i)=>{if(Math.abs(Math.round(x)-x)>1e-6)throw new Error('曲线参数超出协议精度');v.setUint16(2+2*i,Math.round(x),true);});
  v.setUint16(14,token,true);return p;
}
export function gaussianReadbackMatches(d:GaussianDraft,rows:readonly {page:number;flags:number;generation:number;values:number[]}[]):boolean{
  if(rows.length!==2||!rows[0].generation||rows[0].generation!==rows[1].generation)return false;
  try{return rows.every((r,i)=>{const p=gaussianSidePayload(d,i as 0|1,1,15),v=new DataView(p.buffer);
    return r.page===i&&r.flags===(p[1]|4)&&r.values.length===6&&r.values.every((x,j)=>x===v.getUint16(2+2*j,true));});}catch{return false;}
}
