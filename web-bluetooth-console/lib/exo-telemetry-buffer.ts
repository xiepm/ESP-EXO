import type { TelemetrySamplePoint } from "./exo-telemetry-stream.ts";

/** Bounded chart/export history. Wrapping never shifts the full history. */
export class TelemetryCaptureBuffer {
  private slots: (TelemetrySamplePoint | undefined)[];
  private next = 0;
  length = 0;
  private capacity: number;
  constructor(capacity: number) {
    this.capacity = capacity;
    if (!Number.isInteger(capacity) || capacity < 1) throw new Error("Invalid telemetry buffer capacity");
    this.slots = new Array(capacity);
  }
  accept(sample: TelemetrySamplePoint, isNewSample: boolean): void {
    if (isNewSample) {
      this.slots[this.next] = sample;
      this.next = (this.next + 1) % this.capacity;
      this.length = Math.min(this.length + 1, this.capacity);
      return;
    }
    // Match the accumulator's eight-sample reordering window across wraparound.
    for (let offset = 1; offset <= Math.min(8, this.length); offset++) {
      const index = (this.next - offset + this.capacity) % this.capacity;
      const old = this.slots[index]!;
      if (old.webSession === sample.webSession && old.streamSequence === sample.streamSequence &&
          old.sampleSequence === sample.sampleSequence && old.timestampMs === sample.timestampMs) {
        this.slots[index] = sample;
        return;
      }
    }
  }
  recent(limit = this.length): TelemetrySamplePoint[] {
    const count = Math.min(this.length, Math.max(0, Math.floor(limit)));
    return Array.from({length: count}, (_, i) => this.slots[(this.next - count + i + this.capacity) % this.capacity]!);
  }
  clear(): void { this.slots = new Array(this.capacity); this.next = 0; this.length = 0; }
}
