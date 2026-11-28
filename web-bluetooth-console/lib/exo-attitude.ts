/** Same convention as main/exo_attitude.h: QMI body -> world, q=[w,x,y,z],
 * R=Rz(yaw) Ry(pitch) Rx(roll). This is a display conversion, not a second AHRS.
 * Mounting to human forward/left/up remains uncalibrated. */
export type EulerDegrees = [number, number, number];
export function validEuler(v: readonly number[]): boolean {
  return v.length === 3 && v.every(Number.isFinite) &&
    Math.abs(v[0]) <= 180.001 && Math.abs(v[1]) <= 90.001 && Math.abs(v[2]) <= 180.001;
}
export function quaternionToEuler(q: readonly number[]): EulerDegrees | null {
  if(q.length !== 4 || !q.every(Number.isFinite)) return null;
  const norm = Math.hypot(...q);
  if(Math.abs(norm * norm - 1) >= .01) return null;
  const [w,x,y,z] = q.map(v => v / norm), degrees = 180 / Math.PI;
  return [Math.atan2(2*(w*x+y*z),1-2*(x*x+y*y))*degrees,
    Math.asin(Math.max(-1,Math.min(1,2*(w*y-z*x))))*degrees,
    Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))*degrees];
}
/** Near Euler gimbal lock roll/yaw cannot be separated reliably. Keep pitch. */
export function attitudeAxisValue(values: readonly number[], axis: number): number | null {
  if(!validEuler(values) || axis < 0 || axis > 2 || (axis !== 1 && Math.abs(values[1]) >= 89.5)) return null;
  return values[axis];
}
