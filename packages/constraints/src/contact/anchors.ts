import type { RealArray } from "@ningy/physics-core";
import type { ContactFields } from "./contact-batch.js";
/** Body poses addressed by dense body row. Absent rotation describes point masses. */
export interface ContactPose {
  readonly x: RealArray;
  readonly y: RealArray;
  readonly z?: RealArray;
  readonly angle?: RealArray;
  readonly qx?: RealArray;
  readonly qy?: RealArray;
  readonly qz?: RealArray;
  readonly qw?: RealArray;
}
function rotate(
  p: ContactPose,
  body: number,
  x: number,
  y: number,
  z: number,
  inverse: boolean,
  ox: Float64Array,
  oy: Float64Array,
  oz: Float64Array,
  i: number,
  j = i,
  k = i,
): void {
  if (p.angle) {
    const angle = inverse ? -p.angle[body]! : p.angle[body]!,
      s = Math.sin(angle),
      c = Math.cos(angle);
    ox[i] = c * x - s * y;
    oy[j] = s * x + c * y;
    oz[k] = 0;
    return;
  }
  if (p.qw) {
    const sign = inverse ? -1 : 1,
      a = sign * p.qx![body]!,
      b = sign * p.qy![body]!,
      c = sign * p.qz![body]!,
      w = p.qw[body]!;
    const tx = 2 * (b * z - c * y),
      ty = 2 * (c * x - a * z),
      tz = 2 * (a * y - b * x);
    ox[i] = x + w * tx + b * tz - c * ty;
    oy[j] = y + w * ty + c * tx - a * tz;
    oz[k] = z + w * tz + a * ty - b * tx;
    return;
  }
  ox[i] = x;
  oy[j] = y;
  oz[k] = z;
}
export function saveLocalAnchors(
  c: ContactFields,
  i: number,
  p: ContactPose,
  a: number,
  b: number,
): void {
  rotate(p, a, c.rax[i]!, c.ray[i]!, c.raz[i]!, true, c.lax, c.lay, c.laz, i);
  rotate(p, b, c.rbx[i]!, c.rby[i]!, c.rbz[i]!, true, c.lbx, c.lby, c.lbz, i);
}
export function refreshContactArms(
  c: ContactFields,
  i: number,
  p: ContactPose,
  a: number,
  b: number,
): void {
  rotate(p, a, c.lax[i]!, c.lay[i]!, c.laz[i]!, false, c.rax, c.ray, c.raz, i);
  rotate(p, b, c.lbx[i]!, c.lby[i]!, c.lbz[i]!, false, c.rbx, c.rby, c.rbz, i);
}
export function witnessSeparation(
  c: ContactFields,
  i: number,
  p: ContactPose,
  a: number,
  b: number,
): number {
  return (
    (p.x[b]! - p.x[a]! + (c.rbx[i]! - c.rax[i]!)) * c.nx[i]! +
    (p.y[b]! - p.y[a]! + (c.rby[i]! - c.ray[i]!)) * c.ny[i]! +
    ((p.z ? p.z[b]! - p.z[a]! : 0) + (c.rbz[i]! - c.raz[i]!)) * c.nz[i]!
  );
}

/** Sample current arms without changing solver state. */
export function sampleContactArms(
  c: ContactFields,
  i: number,
  p: ContactPose,
  a: number,
  b: number,
  out: Float64Array,
): void {
  rotate(p, a, c.lax[i]!, c.lay[i]!, c.laz[i]!, false, out, out, out, 0, 1, 2);
  rotate(p, b, c.lbx[i]!, c.lby[i]!, c.lbz[i]!, false, out, out, out, 3, 4, 5);
}
