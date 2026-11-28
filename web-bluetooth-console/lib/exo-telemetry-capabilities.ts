import { COMPATIBLE_FIRMWARE_VERSIONS } from "./exo-device-compatibility.ts";
/** Explicitly verified wire formats; unknown firmware never inherits support. */
type FirmwareIdentity = {firmware:readonly number[]} | null | undefined;
export const supportsTelemetryBatch=(info:FirmwareIdentity)=>
  ['0.11.29','0.11.30','0.11.31','0.11.32','0.11.33','0.11.34','0.11.35','0.11.36','0.11.37', '0.11.38', '0.11.39', '0.11.40', '0.11.41', '0.11.42', '0.11.43', '0.11.44', '0.11.45', '0.11.46', '0.11.47', '0.11.48'].includes(info?.firmware.join('.')??'');
export const supportsControlHealth=(info:FirmwareIdentity)=>
  ['0.11.32','0.11.33','0.11.34','0.11.35','0.11.36','0.11.37', '0.11.38', '0.11.39', '0.11.40', '0.11.41', '0.11.42', '0.11.43', '0.11.44', '0.11.45', '0.11.46', '0.11.47', '0.11.48'].includes(info?.firmware.join('.')??'');
export const supportsUsbDiagnostics=(firmware:string)=>
  ['0.11.23','0.11.24','0.11.25','0.11.26','0.11.27','0.11.28','0.11.29','0.11.30','0.11.31','0.11.32','0.11.33','0.11.34','0.11.35','0.11.36','0.11.37', '0.11.38', '0.11.39', '0.11.40', '0.11.41', '0.11.42', '0.11.43', '0.11.44', '0.11.45', '0.11.46', '0.11.47', '0.11.48'].includes(firmware);

/** Semantics of telemetry channel 2, not GET_JOINT or USB raw feedback. */
export function telemetryVelocitySource(firmware?: readonly number[] | string): string {
  const version = typeof firmware === "string" ? firmware : firmware?.join(".");
  if ((version === "0.11.38" || version === "0.11.39" || version === "0.11.40" || version === "0.11.41" || version === "0.11.42" || version === "0.11.43" || version === "0.11.44" || version === "0.11.45" || version === "0.11.46" || version === "0.11.47" || version === "0.11.48")) return "position_estimate";
  if (version && COMPATIBLE_FIRMWARE_VERSIONS.includes(version)) return "motor_reported";
  return "unknown";
}
