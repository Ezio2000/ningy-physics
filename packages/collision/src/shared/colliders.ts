import { SweepAndPrune, type BroadPhase } from "../broadphase/strategies.js";
import { SparseIndex, integer, positive } from "@ningy/physics-core";
import { numberParameter } from "@ningy/physics-config";
import { Float64Columns } from "@ningy/physics-memory";

export const materialParameters = {
  friction: numberParameter(0.5, 0, Number.MAX_VALUE, {
    description: "Coulomb friction coefficient",
  }),
  restitution: numberParameter(0, 0, 1, { description: "Normal restitution coefficient" }),
};
export interface ColliderOptions {
  readonly friction?: number;
  readonly restitution?: number;
  readonly layer?: number;
  readonly mask?: number;
  readonly sensor?: boolean;
}
export interface ContactGeometry {
  a: number;
  b: number;
  nx: number;
  ny: number;
  nz: number;
  depth: number;
  feature: number;
  rax: number;
  ray: number;
  raz: number;
  rbx: number;
  rby: number;
  rbz: number;
  friction: number;
  restitution: number;
  sensor: boolean;
}
export type ContactVisitor = (contact: Readonly<ContactGeometry>) => void;
const columns = [
  "x",
  "y",
  "z",
  "radius",
  "nx",
  "ny",
  "nz",
  "friction",
  "restitution",
  "layer",
  "mask",
  "sensor",
] as const;
export type ProxyFields = Readonly<Record<(typeof columns)[number], Float64Array>>;
export interface RayHit {
  readonly key: number;
  readonly distance: number;
}

/** Cached world-space proxies. A radius of zero encodes an infinite static half-space. */
export abstract class ColliderStore {
  readonly index = new SparseIndex();
  readonly data = new Float64Columns(columns);
  private readonly finite: number[] = [];
  private readonly planes: number[] = [];
  private isDirty = true;
  private readonly scratch: ContactGeometry = {
    a: 0,
    b: 0,
    nx: 0,
    ny: 0,
    nz: 0,
    depth: 0,
    feature: 0,
    rax: 0,
    ray: 0,
    raz: 0,
    rbx: 0,
    rby: 0,
    rbz: 0,
    friction: 0,
    restitution: 0,
    sensor: false,
  };
  candidateCount = 0;
  constructor(private readonly broadPhase: BroadPhase = new SweepAndPrune()) {}

  protected insert(
    key: number,
    radius: number,
    nx: number,
    ny: number,
    nz: number,
    options: ColliderOptions,
  ): void {
    const friction = materialParameters.friction.parse(
      options.friction ?? materialParameters.friction.defaultValue,
    );
    const restitution = materialParameters.restitution.parse(
      options.restitution ?? materialParameters.restitution.defaultValue,
    );
    const layer = integer(options.layer ?? 1, 0, 0xffffffff, "layer"),
      mask = integer(options.mask ?? 0xffffffff, 0, 0xffffffff, "mask");
    if (options.sensor !== undefined && typeof options.sensor !== "boolean")
      throw new TypeError("Expected a boolean sensor flag");
    const i = this.index.add(key);
    this.data.append();
    const f = this.data.fields;
    f.radius[i] = radius;
    f.nx[i] = nx;
    f.ny[i] = ny;
    f.nz[i] = nz;
    f.friction[i] = friction;
    f.restitution[i] = restitution;
    f.layer[i] = layer;
    f.mask[i] = mask;
    f.sensor[i] = options.sensor ? 1 : 0;
    this.isDirty = true;
  }
  remove(key: number): void {
    const row = this.index.remove(key);
    if (row >= 0) {
      this.data.remove(row);
      this.isDirty = true;
    }
  }
  sync(index: SparseIndex, x: Float64Array, y: Float64Array, z?: Float64Array): void {
    const f = this.data.fields;
    for (let i = 0; i < this.index.size; i++) {
      const row = index.rowOf(this.index.keyAt(i));
      f.x[i] = x[row]!;
      f.y[i] = y[row]!;
      if (z) f.z[i] = z[row]!;
    }
  }
  /** Finite intervals are sorted by their left endpoint. Half-spaces stay outside the sort. */
  detect(visit: ContactVisitor): void {
    const f = this.data.fields;
    if (this.isDirty) {
      this.finite.length = 0;
      this.planes.length = 0;
      for (let i = 0; i < this.index.size; i++)
        (f.radius[i] === 0 ? this.planes : this.finite).push(i);
      this.isDirty = false;
    }
    this.candidateCount = 0;
    this.broadPhase.pairs(f, this.finite, (a, b) => {
      if (this.index.keyAt(a) < this.index.keyAt(b)) this.test(a, b, false, visit);
      else this.test(b, a, false, visit);
    });
    for (const a of this.finite) for (const b of this.planes) this.test(a, b, true, visit);
  }
  protected abstract roundPair(f: ProxyFields, a: number, b: number, out: ContactGeometry): boolean;
  private test(a: number, b: number, plane: boolean, visit: ContactVisitor): void {
    const f = this.data.fields,
      c = this.scratch;
    if (!(f.layer[a]! & f.mask[b]!) || !(f.layer[b]! & f.mask[a]!)) return;
    this.candidateCount++;
    if (plane) {
      c.nx = -f.nx[b]!;
      c.ny = -f.ny[b]!;
      c.nz = -f.nz[b]!;
      const distance =
        (f.x[b]! - f.x[a]!) * c.nx + (f.y[b]! - f.y[a]!) * c.ny + (f.z[b]! - f.z[a]!) * c.nz;
      c.depth = f.radius[a]! - distance;
      if (c.depth < 0) return;
    } else if (!this.roundPair(f, a, b, c)) return;
    c.a = this.index.keyAt(a);
    c.b = this.index.keyAt(b);
    c.feature = 0;
    const ra = f.radius[a]!,
      rb = f.radius[b]!;
    c.rax = ra * c.nx;
    c.ray = ra * c.ny;
    c.raz = ra * c.nz;
    if (plane) {
      c.rbx = f.x[a]! - f.x[b]! + c.rax - c.depth * c.nx;
      c.rby = f.y[a]! - f.y[b]! + c.ray - c.depth * c.ny;
      c.rbz = f.z[a]! - f.z[b]! + c.raz - c.depth * c.nz;
    } else {
      c.rbx = -rb * c.nx;
      c.rby = -rb * c.ny;
      c.rbz = -rb * c.nz;
    }
    c.friction = Math.sqrt(f.friction[a]!) * Math.sqrt(f.friction[b]!);
    c.restitution = Math.max(f.restitution[a]!, f.restitution[b]!);
    c.sensor = !!(f.sensor[a] || f.sensor[b]);
    visit(c);
  }
  protected cast(
    ox: number,
    oy: number,
    oz: number,
    dx: number,
    dy: number,
    dz: number,
    limit: number,
    mask: number,
  ): RayHit | undefined {
    if (!(limit >= 0)) throw new RangeError("Invalid ray distance");
    integer(mask, 0, 0xffffffff, "mask");
    const f = this.data.fields;
    let best = limit,
      found = -1;
    for (let i = 0; i < this.index.size; i++) {
      if (!(mask & f.layer[i]!)) continue;
      const x = ox - f.x[i]!,
        y = oy - f.y[i]!,
        z = oz - f.z[i]!,
        r = f.radius[i]!;
      let distance = 0;
      if (r === 0) {
        const s = x * f.nx[i]! + y * f.ny[i]! + z * f.nz[i]!;
        if (s > 0) {
          const approach = dx * f.nx[i]! + dy * f.ny[i]! + dz * f.nz[i]!;
          if (approach >= 0) continue;
          distance = -s / approach;
        }
      } else {
        const c = x * x + y * y + z * z - r * r;
        if (c > 0) {
          const b = x * dx + y * dy + z * dz,
            disc = b * b - c;
          if (b >= 0 || disc < 0) continue;
          // Rationalized smaller quadratic root avoids cancellation near the surface.
          distance = c / (-b + Math.sqrt(disc));
        }
      }
      const key = this.index.keyAt(i);
      if (distance < best || (distance === best && (found < 0 || key < found))) {
        found = key;
        best = distance;
      }
    }
    return found < 0 ? undefined : { key: found, distance: best };
  }
  protected radius(value: number): number {
    return positive(value, "radius");
  }
}
