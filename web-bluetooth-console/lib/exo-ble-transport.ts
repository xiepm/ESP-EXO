import { Opcode, type ExoBleResponse } from "./exo-ble-protocol.ts";

/** Check ownership when a queued operation actually starts, not when enqueued. */
export function enqueueBleOperation<T>(
  previous: Promise<unknown>, validate: () => void, run: () => Promise<T>,
): Promise<T> {
  return previous.catch(() => undefined).then(() => {
    validate();
    return run();
  });
}

const readOpcodes = new Set<number>(Object.entries(Opcode)
  .filter(([name]) => name.startsWith("GET_"))
  .map(([, opcode]) => opcode));

/** A received BUSY/NOT_READY is a completed transaction. Read again with a
 * fresh ID (the device caches old ACKs); never re-execute a control command.
 * Missing Notify is handled separately using the identical frame and ID. */
export async function readWithBusyRetry(
  opcode: number,
  attempt: () => Promise<ExoBleResponse>,
  validate: () => void,
  onRetry: (response: ExoBleResponse, delayMs: number) => void,
  sleep = (ms: number) => new Promise<void>((resolve) => setTimeout(resolve, ms)),
): Promise<ExoBleResponse> {
  for (let retry = 0; ; retry++) {
    validate();
    const response = await attempt();
    if (!readOpcodes.has(opcode) || response.kind !== "ack" ||
        ![0x10, 0x11].includes(response.result) || retry >= 2) return response;
    const delayMs = 150 * (retry + 1);
    onRetry(response, delayMs);
    await sleep(delayMs);
  }
}

export function responseOfKind<K extends ExoBleResponse["kind"]>(
  response: ExoBleResponse, kind: K,
): Extract<ExoBleResponse, { kind: K }> {
  if (response.kind !== kind) {
    if (response.kind === "ack") {
      const hint = response.result === 0x13 && response.requestOpcode === Opcode.GET_GAIT_STATUS
        ? "；请更新修复步态状态编码的固件" : "";
      throw new Error(`设备读取 ${kind} 失败：${response.resultName} ` +
        `(0x${response.result.toString(16).padStart(2, "0")})，` +
        `opcode=0x${response.requestOpcode.toString(16).padStart(2, "0")}，` +
        `request_id=${response.requestId}，detail=${response.detail}${hint}`);
    }
    throw new Error(`设备返回了 ${response.kind}，但当前操作需要 ${kind}`);
  }
  return response as Extract<ExoBleResponse, { kind: K }>;
}
