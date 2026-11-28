"use client";
import { useEffect, useMemo, useRef, useState } from "react";
import { buildGaitPlayback, buildRecordingPlayback, MAX_PLAYBACK_BYTES, parseRecordingPlayback, playbackStep, playbackWindow,
  type RecordingPlayback } from "@/lib/exo-recording-playback";
import { readRecordingMeta, readRecordingSamples, type RecordingMeta, type WalkRecorder } from "@/lib/exo-walk-recording";
import { readGaitBundle } from "@/lib/exo-gait-history";
import TelemetryScope from "./telemetry-scope";

export function useRecordingPlayback(visible: boolean) {
  const [data, setData] = useState<RecordingPlayback | null>(null);
  const [segmentIndex, setSegmentIndex] = useState(0), [position, setPosition] = useState(0);
  const [playing, setPlaying] = useState(false), [speed, setSpeed] = useState(1);
  const [busy, setBusy] = useState(false), [error, setError] = useState("");
  const generation = useRef(0), positionRef = useRef(0);
  const segment = data?.segments[segmentIndex] ?? null;
  function seek(seconds: number) {
    const value = Math.max(0, Math.min(segment?.duration ?? 0, seconds));
    positionRef.current = value; setPosition(value);
  }
  // This clock only controls local display. It has no device/recording writer.
  useEffect(() => {
    if (!playing || !visible || !segment) return;
    let previous = performance.now();
    const timer = window.setInterval(() => {
      const now = performance.now(), next = Math.min(segment.duration, positionRef.current + (now - previous) / 1000 * speed);
      previous = now; positionRef.current = next; setPosition(next);
      if (next >= segment.duration) setPlaying(false);
    }, 50);
    return () => window.clearInterval(timer);
  }, [playing, visible, segment, speed]);
  useEffect(() => {
    const pauseHidden = () => { if (document.hidden) setPlaying(false); };
    document.addEventListener("visibilitychange", pauseHidden);
    return () => { generation.current++; document.removeEventListener("visibilitychange", pauseHidden); };
  }, []);
  useEffect(() => {
    if (visible) return;
    const timer = window.setTimeout(() => setPlaying(false), 0);
    return () => window.clearTimeout(timer);
  }, [visible]);
  async function load(get: () => Promise<RecordingPlayback>) {
    const token = ++generation.current; setBusy(true); setError(""); setPlaying(false);
    try {
      const next = await get();
      if (token !== generation.current) return;
      setData(next); setSegmentIndex(0); positionRef.current = 0; setPosition(0);
    } catch (cause) { if (token === generation.current) setError(cause instanceof Error ? cause.message : String(cause)); }
    finally { if (token === generation.current) setBusy(false); }
  }
  async function loadFile(file: File) {
    await load(async () => {
      if (file.size > MAX_PLAYBACK_BYTES) throw new Error("文件超过 64 MB，请分段导出后回放");
      return parseRecordingPlayback(await file.text(), file.name);
    });
  }
  async function loadSaved(meta: RecordingMeta, recorder: WalkRecorder | null) {
    await load(async () => {
      const current = recorder?.meta.id === meta.id ? recorder : null;
      const rows = current ? current.samples() : await readRecordingSamples(meta.id);
      const snapshot = current?.meta ?? await readRecordingMeta(meta.id);
      return buildRecordingPlayback(`本地记录 · ${new Date(meta.startedAt).toLocaleString()}`, rows, snapshot.events, snapshot.diagnosticCount, snapshot.context);
    });
  }
  async function loadGait(id: string) {
    await load(async () => {
      const bundle = await readGaitBundle(id);
      return buildGaitPlayback(bundle.record, bundle.points);
    });
  }
  function close() {
    generation.current++; setBusy(false); setPlaying(false); setData(null); setError(""); seek(0);
  }
  function selectSegment(index: number) {
    setPlaying(false); setSegmentIndex(index); positionRef.current = 0; setPosition(0);
  }
  function toggle() {
    if (!segment || busy || segment.duration === 0) return;
    if (!playing && positionRef.current >= segment.duration) seek(0);
    setPlaying(value => !value);
  }
  return { data, segment, segmentIndex, position, playing, speed, busy, error,
    setSpeed, seek, toggle, close, selectSegment, loadFile, loadSaved, loadGait,
    step: (direction: -1 | 1) => { setPlaying(false); if (segment) seek(playbackStep(segment, positionRef.current, direction)); },
    restart: () => { setPlaying(false); seek(0); } };
}

export function RecordingPlaybackPanel({ playback, onOpenRecords }: { playback: ReturnType<typeof useRecordingPlayback>; onOpenRecords?: () => void }) {
  const input = useRef<HTMLInputElement>(null);
  const [windowSeconds, setWindowSeconds] = useState(10), [autoScale, setAutoScale] = useState(true);
  const [left, setLeft] = useState(true), [right, setRight] = useState(true);
  const { data, segment } = playback;
  const points = useMemo(() => segment ? playbackWindow(segment, playback.position, windowSeconds) : [],
    [segment, playback.position, windowSeconds]);
  const time = (seconds: number) => `${Math.floor(seconds / 60).toString().padStart(2, "0")}:${(seconds % 60).toFixed(2).padStart(5, "0")}`;
  return <section className="exo-playback" aria-label="记录文件回放">
    <div className="exo-card-heading">
      <div><h3>记录文件回放</h3></div>
      <span className="exo-state-chip muted">{data ? "历史回放" : "离线查看"}</span>
    </div>
    <div className="exo-export-row">
      <input ref={input} type="file" accept=".csv,.jsonl,.ndjson,.json" aria-label="选择回放记录文件" hidden
        onChange={event => { const file = event.currentTarget.files?.[0]; event.currentTarget.value = ""; if (file) void playback.loadFile(file); }}/>
      <button type="button" className="exo-button secondary" disabled={playback.busy} onClick={() => input.current?.click()}>{playback.busy ? "正在读取…" : "导入记录文件"}</button>
      {onOpenRecords && <button type="button" className="exo-button secondary" onClick={onOpenRecords}>查看已保存的数据记录</button>}
      {(data || playback.busy) && <button type="button" className="exo-button ghost" onClick={playback.close}>退出回放，显示实时波形</button>}
    </div>
    {playback.error && <p className="exo-inline-warning" role="alert">导入失败：{playback.error}{data ? "。仍保留上一次回放记录。" : ""}</p>}
    {data && segment && <>
      <p className="exo-playback-filename">{data.name} · {data.sampleCount} 个采样时刻 · 当前段约 {segment.rateHz.toFixed(1)} Hz</p>
      <p>正在查看历史数据；播放、拖动和退出只改变图表。实时采集及正在进行的记录保持原状态。</p>
      {data.warnings.map(message => <p key={message} className="exo-scope-hint">{message}</p>)}
      <div className="exo-scope-toolbar">
        {data.segments.length > 1 && <label>记录分段<select aria-label="回放分段" value={playback.segmentIndex} onChange={e => playback.selectSegment(Number(e.target.value))}>
          {data.segments.map((s, i) => <option key={i} value={i}>{i + 1} / {data.segments.length} · {s.samples.length} 点 · {time(s.duration)}</option>)}
        </select></label>}
        <label>速度<select aria-label="回放速度" value={playback.speed} onChange={e => playback.setSpeed(Number(e.target.value))}>{[0.25, 0.5, 1, 2, 4].map(v => <option key={v} value={v}>{v}×</option>)}</select></label>
        <label>时间窗口<select aria-label="回放时间窗口" value={windowSeconds} onChange={e => setWindowSeconds(Number(e.target.value))}>{[2, 5, 10, 20, 30].map(v => <option key={v} value={v}>{v} 秒</option>)}</select></label>
        <label>纵轴<select aria-label="回放纵轴" value={autoScale ? "auto" : "fixed"} onChange={e => setAutoScale(e.target.value === "auto")}><option value="auto">自动量程</option><option value="fixed">固定量程</option></select></label>
        <label className="scope-check left"><input type="checkbox" checked={left} onChange={e => setLeft(e.target.checked)}/>左髋</label>
        <label className="scope-check right"><input type="checkbox" checked={right} onChange={e => setRight(e.target.checked)}/>右髋</label>
      </div>
      <div className="exo-export-row">
        <button type="button" className="exo-button primary" disabled={playback.busy || !segment.duration} onClick={playback.toggle}>{playback.playing ? "暂停回放" : playback.position >= segment.duration && segment.duration > 0 ? "重新播放" : "播放回放"}</button>
        <button type="button" className="exo-button secondary" disabled={playback.busy} onClick={playback.restart}>回到开头</button>
        <button type="button" className="exo-button ghost" disabled={playback.busy || playback.position <= 0} onClick={() => playback.step(-1)}>上一帧</button>
        <button type="button" className="exo-button ghost" disabled={playback.busy || playback.position >= segment.duration} onClick={() => playback.step(1)}>下一帧</button>
        <output aria-label="回放时间">{time(playback.position)} / {time(segment.duration)} · {playback.playing ? "播放中" : playback.position >= segment.duration ? "已到结尾" : "已暂停"}</output>
      </div>
      <label className="exo-playback-timeline">回放进度
        <input type="range" aria-label="回放进度" min={0} max={segment.duration || 1} step={0.001} value={playback.position}
          disabled={playback.busy || !segment.duration} onChange={e => playback.seek(Number(e.target.value))}/>
      </label>
      {!!segment.markers.length && <div className="exo-playback-markers"><p>人工动作标记（按主机接收时间定位到附近采样，不是硬件精确时刻）：</p>
        {segment.markers.map((marker, i) => <button type="button" key={i} className="exo-button ghost" onClick={() => playback.seek(marker.seconds)}>{time(marker.seconds)} · {marker.label}</button>)}
      </div>}
      <TelemetryScope clockLabel={data.clockLabel} phaseOrigin={playback.data?.phaseOrigin} samples={[]} pointsOverride={points} windowSeconds={windowSeconds} rateHz={segment.rateHz}
        channelMask={segment.channelMask} autoScale={autoScale} showLeft={left} showRight={right}
        paused={!playback.playing} reception="replay"/>
    </>}
  </section>;
}
