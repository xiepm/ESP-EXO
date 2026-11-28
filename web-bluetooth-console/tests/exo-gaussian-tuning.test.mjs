import test from 'node:test';
import assert from 'node:assert/strict';
import {gaussianDefaults,gaussianComponents,validGaussianDraft,gaussianLevelPreview,gaussianCSV} from '../lib/exo-gaussian-tuning.ts';
import {gaussianPreview,adaptiveDefaults} from '../lib/exo-adaptive.ts';
// Numerical kernel fixtures keep their original explicit parameters.
const kernelFixture=()=>{const d=gaussianDefaults();d.maximumNm=.5;d.left={extAmplitude:.5,flexAmplitude:.5,extCenter:10,flexCenter:60,extSigma:8,flexSigma:8};d.right={...d.left};return d;};
const close=(a,b)=>assert.ok(Math.abs(a-b)<1e-10,`${a} != ${b}`);
test('MATLAB formula matches known centre, sigma and circular boundary values',()=>{
 const d=kernelFixture();d.left.flexAmplitude=0;d.left.extAmplitude=10;
 close(gaussianComponents(d,'left',10).extension,-10);
 close(gaussianComponents(d,'left',18).extension,-10*Math.exp(-.5));
 close(gaussianComponents(d,'left',0).total,gaussianComponents(d,'left',100).total);
 close(gaussianComponents(d,'left',-2).total,gaussianComponents(d,'left',98).total);
 const normal=gaussianComponents(d,'left',18).total;d.reverse=true;
 close(gaussianComponents(d,'left',18).total,-normal);
});
test('periodic preview matches existing firmware-equivalent function over a cycle',()=>{
 const d=kernelFixture();d.kernel='firmware';
 const c=adaptiveDefaults();c.overall_strength=1;Object.assign(c.left,{enabled:1,strength:1,
  flex_amplitude_nm:.5,ext_amplitude_nm:.5,flex_peak_phase:.6,ext_peak_phase:.1,flex_width:.08,ext_width:.08});
 for(let i=0;i<=1000;i++)close(gaussianComponents(d,'left',i/10).total,gaussianPreview(c,'left',i/1000));
});
test('left/right are independent; zero, overlapping peaks and invalid parameters',()=>{
 const d=gaussianDefaults();d.left.extCenter=d.left.flexCenter=30;d.left.flexSigma=d.left.extSigma;
 close(gaussianComponents(d,'left',30).total,0);
 assert.notEqual(gaussianComponents(d,'right',30).total,0);
 for(const v of [NaN,Infinity,-1,31]) {const bad=gaussianDefaults();bad.left.extSigma=v;assert.equal(validGaussianDraft(bad),false);assert.equal(gaussianComponents(bad,'left',20),null);assert.throws(()=>gaussianCSV(bad));}
 assert.equal(validGaussianDraft(null),false);assert.equal(validGaussianDraft({schema:1}),false);
});
test('static preview applies side level and cap explicitly; empty/invalid values cannot show outputs',()=>{
 close(gaussianLevelPreview(2,50,.5),.25);close(gaussianLevelPreview(-2,50,.5),-.25);
 close(gaussianLevelPreview(2,0,.5),0);close(gaussianLevelPreview(2,100,0),0);
 for(const args of [[NaN,100,.5],[1,-1,.5],[1,101,.5],[1,50,-1]])assert.equal(gaussianLevelPreview(...args),null);
});
test('CSV retains both signed components and explicit kernel without hardware metadata',()=>{
 const text=gaussianCSV(gaussianDefaults()),rows=text.trim().split('\n');
 assert.equal(rows.length,1002);assert.equal(rows[1].split(',')[0],'matlab');
 assert.equal(rows.at(-1).split(',')[1],'100');
 for(const row of rows.slice(1)) {const v=row.split(',').slice(1).map(Number);close(v[1]+v[2],v[3]);close(v[4]+v[5],v[6]);}
});

import {gaitDefaults,gaitTimeline,gaitAt,gaitSeries,gaitCSV,validGait} from '../lib/exo-gaussian-gait.ts';
import {gaussianSidePayload,gaussianReadbackMatches,supportsGaussianDevice} from '../lib/exo-gaussian-tuning.ts';
import {encodeRequest,Opcode,parseResponse} from '../lib/exo-ble-protocol.ts';
import {readFileSync} from 'node:fs';
test('MATLAB reference shares peaks, keeps zero extrema velocity and continuous transition velocity',()=>{
 const p=gaitDefaults(),d=gaussianDefaults(),tl=gaitTimeline(p);close(tl.total,9.6);
 for(let i=0;i<p.cycles;i++){
  const b=tl.bounds[i],T=tl.durations[i],start=gaitAt(b,p,d,'left',tl),valley=gaitAt(b+.58*T,p,d,'left',tl);
  close(start.angle,tl.peaks[i]);close(start.velocity,0);close(valley.angle,tl.valleys[i]);close(valley.velocity,0);
  for(const time of [b+.58*T,b+.85*T,tl.bounds[i+1]]){
   if(time>=tl.total)continue;
   const l=gaitAt(time-1e-8,p,d,'left',tl),r=gaitAt(time+1e-8,p,d,'left',tl);
   assert.ok(Math.abs(l.angle-r.angle)<1e-5);assert.ok(Math.abs(l.velocity-r.velocity)<1e-4);
  }
 }
 const end=gaitAt(tl.total,p,d,'left',tl);close(end.reference,0);close(end.localPhase,1);assert.equal(end.cycle,8);
});
test('input phase multiplier accumulates across variable periods without modifying gait or waveform amplitude',()=>{
 const d=gaussianDefaults(),p=gaitDefaults();p.offset=-2.5;p.rate=1.1;
 const tl=gaitTimeline(p),r=gaitAt(tl.bounds[3]+.25*tl.durations[3],p,d,'left',tl);
 close(r.reference,25);close(r.input,55);close(r.drift,30);close(r.error,30);
 close(r.inputTorque,gaussianComponents(d,'left',55).total);
 const p2={...p,amplitude:40};close(gaitAt(r.time,p2,d,'left').inputTorque,r.inputTorque);
 assert.equal(validGait({...p,cycles:1.5}),false);
 const rows=gaitSeries(p,d,'left').rows;assert.equal(rows.length,1201);assert.ok(rows.every((r,i)=>i===0||r.time>rows[i-1].time));
 assert.match(gaitCSV(p,d,'left'),/^source,side,kernel,time,/);
});
test('versioned 20-byte write, exact readback and mismatch checks',()=>{
 const d=gaussianDefaults(),rows=[];
 for(let side=0;side<2;side++){
  const p=gaussianSidePayload(d,side,42,15);assert.equal(encodeRequest(Opcode.STAGE_GAUSSIAN,1,p).length,20);
  p[1]|=4;p[14]=3;p[15]=0;
  const r=parseResponse(Uint8Array.of(1,Opcode.GET_GAUSSIAN|128,1,16,...p));assert.equal(r.kind,'gaussian');rows.push(r);
 }
 assert.equal(gaussianReadbackMatches(d,rows),true);
 rows[1].generation++;assert.equal(gaussianReadbackMatches(d,rows),false);rows[1].generation--;
 rows[0].values[0]++;assert.equal(gaussianReadbackMatches(d,rows),false);
 assert.equal(supportsGaussianDevice([0,11,45]),true);assert.equal(supportsGaussianDevice([0,11,44]),false);assert.equal(supportsGaussianDevice([0,11,49]),false);
 d.left.extAmplitude=15.01;assert.throws(()=>gaussianSidePayload(d,0,1,15));
 d.left.extAmplitude=.5;d.left.extSigma=1;assert.throws(()=>gaussianSidePayload(d,0,1,15));
});
test('web and compiled C kernels agree at 2002 input phases',()=>{
 const rows=readFileSync(new URL('./fixtures/gaussian-kernels-v1.csv',import.meta.url),'utf8').trim().split('\n').slice(1);
 assert.equal(rows.length,2002);const d=kernelFixture();
 for(const row of rows){const [kernel,i,value]=row.split(',').map(Number);d.kernel=kernel?'matlab':'firmware';assert.ok(Math.abs(gaussianComponents(d,'left',i/10).total-value)<2e-6);}
});

import {gaussianMaximum,gaussianWithMaximum,validGaussianSettings} from '../lib/exo-gaussian-tuning.ts';
test('explicit maximum is independent of peaks, migrates legacy drafts and constrains both sides',()=>{
 const d=kernelFixture();d.right.flexAmplitude=.4;
 const larger=gaussianWithMaximum(d,3);assert.equal(gaussianMaximum(larger),3);assert.equal(larger.left.extAmplitude,.5);
 assert.equal(validGaussianSettings(larger),true);assert.throws(()=>gaussianSidePayload(larger,0,1,2));
 const lower=gaussianWithMaximum(larger,.2);assert.equal(lower.left.extAmplitude,.2);assert.equal(lower.right.flexAmplitude,.2);
 assert.equal(d.left.extAmplitude,.5); // immutable
 const legacy={...d};delete legacy.maximumNm;assert.equal(gaussianMaximum(legacy),.5);
 assert.equal(validGaussianSettings({...d,maximumNm:.1}),false);
 assert.throws(()=>gaussianSidePayload({...d,maximumNm:.1},0,1,15));
 assert.equal(validGaussianSettings(gaussianWithMaximum(d,NaN)),false);
});
