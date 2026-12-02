import { numberParameter, type NumericParameter } from "@ningy/physics-config";
import type { RealArray } from "@ningy/physics-core";
const inherit = (description: string, unit: string): NumericParameter => {
  const schema = numberParameter(-1, -1, 1e12, { description, unit });
  return {
    ...schema,
    parse(v) {
      const n = schema.parse(v);
      if (n < 0 && n !== -1) throw new RangeError(description);
      return n;
    },
  };
};
export const motionLimitParameters = {
  maxLinearSpeed: inherit("Maximum linear speed (-1 is unrestricted)", "m/s"),
  maxAngularSpeed: inherit("Maximum angular speed (-1 is unrestricted)", "rad/s"),
  linearLock: numberParameter(
    0,
    0,
    7,
    { description: "Locked world translation axes, X=1 Y=2 Z=4" },
    "integer",
  ),
  angularLock: numberParameter(
    0,
    0,
    7,
    { description: "Locked world rotation axes, X=1 Y=2 Z=4" },
    "integer",
  ),
  linearSleepThreshold: inherit("Per-body sleep speed (-1 inherits world)", "m/s"),
  angularSleepThreshold: inherit("Per-body sleep spin (-1 inherits world)", "rad/s"),
  sleepDelay: inherit("Per-body sleep delay (-1 inherits world)", "s"),
  solverIterationOverride: numberParameter(
    0,
    0,
    1024,
    { description: "Minimum velocity passes on rows touching this body" },
    "integer",
  ),
};
export const motionLimitFields = Object.keys(
  motionLimitParameters,
) as (keyof typeof motionLimitParameters)[];
export const AxisLock = Object.freeze({ none: 0, x: 1, y: 2, z: 4, all: 7 });
type LimitColumns = Readonly<Record<keyof typeof motionLimitParameters, RealArray>>;
interface MotionColumns extends LimitColumns {
  readonly vx: RealArray;
  readonly vy: RealArray;
  readonly vz?: RealArray;
  readonly omega?: RealArray;
  readonly wx?: RealArray;
  readonly wy?: RealArray;
  readonly wz?: RealArray;
}
function clamp(
  vx: RealArray,
  vy: RealArray | undefined,
  vz: RealArray | undefined,
  i: number,
  cap: number,
): void {
  if (cap < 0) return;
  const speed = Math.hypot(vx[i]!, vy?.[i] ?? 0, vz?.[i] ?? 0);
  if (speed > cap) {
    const s = cap / speed;
    vx[i] = vx[i]! * s;
    if (vy) vy[i] = vy[i]! * s;
    if (vz) vz[i] = vz[i]! * s;
  }
}
export function enforceVelocity(f: MotionColumns, i: number): void {
  const lm = f.linearLock[i]!,
    am = f.angularLock[i]!;
  if (lm & 1) f.vx[i] = 0;
  if (lm & 2) f.vy[i] = 0;
  if (f.vz && lm & 4) f.vz[i] = 0;
  clamp(f.vx, f.vy, f.vz, i, f.maxLinearSpeed[i]!);
  if (f.omega) {
    if (am & 4) f.omega[i] = 0;
    clamp(f.omega, undefined, undefined, i, f.maxAngularSpeed[i]!);
  } else if (f.wx && f.wy && f.wz) {
    if (am & 1) f.wx[i] = 0;
    if (am & 2) f.wy[i] = 0;
    if (am & 4) f.wz[i] = 0;
    clamp(f.wx, f.wy, f.wz, i, f.maxAngularSpeed[i]!);
  }
}
