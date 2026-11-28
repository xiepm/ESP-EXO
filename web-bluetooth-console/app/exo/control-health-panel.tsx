'use client';
import type {TelemetrySamplePoint} from '@/lib/exo-telemetry-stream';
import {decodeHealth,FAULT_DETAILS,HEALTH_STAGES} from '@/lib/exo-control-health';
const value=(n:number|null)=>n===null?'无效数值':n.toFixed(2);
export default function ControlHealthPanel({samples}:{samples:readonly TelemetrySamplePoint[]}) {
 const last=samples.at(-1);if(!last)return null;
 const rows=samples.filter(s=>s.webSession===last.webSession&&s.streamSequence===last.streamSequence&&s.healthExpected);
 if(!rows.length)return null;
 const complete=rows.filter(s=>s.controlHealthWords),sample=complete.at(-1);
 const h=sample?decodeHealth(sample.controlHealthWords!):null;
 const age=sample?((last.timestampMs-sample.timestampMs)>>>0):null;
 return <section className="exo-card exo-control-health" aria-label="控制周期与首次锁存证据">
 <h3>控制周期与首次锁存证据</h3>
 <p>每秒上传一次。完整 {complete.length} / 已标记 {rows.length} 组。{age!==null?`最近完整诊断距当前波形 ${age} ms。`:'等待完整诊断。'}缺页不补零。</p>
 {h&&<>
 <p>统计至控制序号 {h.sequence}（已完成周期，与波形采样序号不同），覆盖 {h.count} 轮；实际频率 {h.frequencyHz?.toFixed(1)??'—'} Hz / 目标 100 Hz。</p>
 <div className="exo-data-grid">
 <div><span>执行耗时：平均 / 最大</span><b>{h.meanExecutionUs} / {h.maxExecutionUs} μs</b></div>
 <div><span>控制间隔：最近 / 最大</span><b>{h.lastPeriodUs} / {h.maxPeriodUs} μs</b></div>
 <div><span>本窗口超期 / 跳周期</span><b>{h.misses} / {h.skips}</b></div>
 <div><span>启动以来超期 / 跳周期</span><b>{h.totalMisses} / {h.totalSkips}</b></div>
 <div><span>最大唤醒迟到（tick精度）</span><b>{h.maxWakeUs} μs</b></div>
 </div>
 <table><thead><tr><th>执行阶段</th><th>最近 μs</th><th>窗口最大 μs</th></tr></thead><tbody>{HEALTH_STAGES.map((name,i)=><tr key={name}><td>{name}</td><td>{h.stageLast[i]===65535?'≥65535':h.stageLast[i]}</td><td>{h.stageMax[i]===65535?'≥65535':h.stageMax[i]}</td></tr>)}</tbody></table>
 <p>阶段耗时包含被其他任务抢占的等待；各阶段最大值可能发生在不同周期，不能相加。反馈读取阶段读取的是缓存；CAN阶段是提交命令，不代表总线完成时间。</p>
 <div className="exo-joint-grid">{h.faults.map((f,i)=><section key={i} className="exo-card"><h4>{i?'右腿':'左腿'}首次锁存</h4>
 {!f.present?<p>未保存首次锁存。</p>:<>
 <p>启动代次 {f.epoch} · 控制序号 {f.sequence} · 主控 {(f.timeMs/1000).toFixed(3)} s</p>
 <p>{FAULT_DETAILS.filter((_,b)=>f.detail&(1<<b)).join('；')}（判据位 0x{f.detail.toString(16)}，故障位 {f.faults}）</p>
 <p>控制间隔 {f.dtUs} μs；反馈间隔 {f.feedbackIntervalUs} μs；反馈年龄 {f.ageUs} μs；双侧时差 {f.skewUs} μs。故障时基础输入标记（跳变等判据另查）：{f.inputValid?'通过':'未通过'}。</p>
 <table><thead><tr><th>输入</th><th>角度 °</th><th>速度 °/s</th></tr></thead><tbody>
 <tr><td>此前源反馈</td><td>{f.previousPresent?value(f.previousAngle):'无此前源'}</td><td>{f.previousPresent?value(f.previousSpeed):'—'}</td></tr>
 <tr><td>故障时</td><td>{value(f.angle)}</td><td>{value(f.speed)}</td></tr>
 <tr><td>下一控制周期</td><td>{f.postPresent?value(f.postAngle):'未捕获'}</td><td>{f.postPresent?value(f.postSpeed):'—'}</td></tr>
 </tbody></table><p>下一周期间隔 {f.postPresent?f.postDtUs:'—'} μs；下一输入 {f.postPresent?(f.postValid?'有效':'无效'):'尚未捕获'}。下一控制周期可能复用同一源反馈。</p>
 </>}
 </section>)}</div>
 <p>首次证据在下一次明确启动时重置；STOP和蓝牙重连不会清除。上传用于定位，保护条件保持原样。断电会清除尚未导出的设备记录。</p>
 </>}
 </section>;
}
