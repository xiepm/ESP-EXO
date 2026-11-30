import type {TelemetryStartValues} from './exo-ble-protocol.ts';

/** Only telemetry transport changes; the assistance strategy is independent. */
export function telemetryPlan(request:TelemetryStartValues, level:number):TelemetryStartValues {
  if(level>=2)return {rateHz:5,channelMask:request.channelMask,batchNotifications:false,
    assistDiagnostics:false,phaseTrace:false,auxiliaryAfo:false,observationPhases:false};
  if(level===1)return {...request,auxiliaryAfo:false};
  return {...request};
}

/** An explicit rejection may be retried with fewer optional features. A lost
 * ACK / GATT failure has an unknown outcome and must propagate to the caller. */
export function canFallbackTelemetry(result:number, level:number):boolean {
  return level<2&&(result===0x24||result===0x10);
}
