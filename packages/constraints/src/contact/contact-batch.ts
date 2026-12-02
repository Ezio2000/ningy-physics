import type { SparseIndex } from "@ningy/physics-core";
import { Float64Columns } from "@ningy/physics-memory";
import type { ContactGeometry } from "@ningy/physics-collision";

const columns = [
  "keyA",
  "keyB",
  "a",
  "b",
  "stamp",
  "nx",
  "ny",
  "nz",
  "depth",
  "armA",
  "armB",
  "friction",
  "restitution",
  "sensor",
  "normalMass",
  "tangentMass",
  "targetVelocity",
  "targetSeparation",
  "normalImpulse",
  "tx",
  "ty",
  "tz",
] as const;
export type ContactFields = Readonly<Record<(typeof columns)[number], Float64Array>>;

/** Persistent one-point round-shape manifolds. Pair identity uses stable entity slots, independent of dense rows. */
export class ContactBatch {
  readonly data = new Float64Columns(columns);
  private readonly pairs = new Map<number, Map<number, number>>();
  private frame = 0;
  get size(): number {
    return this.data.size;
  }
  begin(): void {
    this.frame++;
  }
  touch(c: Readonly<ContactGeometry>, bodies: SparseIndex): void {
    let partners = this.pairs.get(c.a);
    if (!partners) {
      partners = new Map();
      this.pairs.set(c.a, partners);
    }
    let i = partners.get(c.b);
    if (i === undefined) {
      i = this.data.append();
      partners.set(c.b, i);
    }
    const f = this.data.fields;
    // A different contact frame invalidates the cached axis and tangential impulse.
    if (f.nx[i]! * c.nx + f.ny[i]! * c.ny + f.nz[i]! * c.nz < 0.95) {
      f.normalImpulse[i] = 0;
      f.tx[i] = 0;
      f.ty[i] = 0;
      f.tz[i] = 0;
    }
    f.keyA[i] = c.a;
    f.keyB[i] = c.b;
    f.a[i] = bodies.rowOf(c.a);
    f.b[i] = bodies.rowOf(c.b);
    f.stamp[i] = this.frame;
    f.nx[i] = c.nx;
    f.ny[i] = c.ny;
    f.nz[i] = c.nz;
    f.depth[i] = c.depth;
    f.armA[i] = c.armA;
    f.armB[i] = c.armB;
    f.friction[i] = c.friction;
    f.restitution[i] = c.restitution;
    f.sensor[i] = Number(c.sensor);
  }
  end(): void {
    const stamps = this.data.fields.stamp;
    for (let i = this.size - 1; i >= 0; i--) if (stamps[i] !== this.frame) this.remove(i);
  }
  forget(key: number): void {
    const f = this.data.fields;
    for (let i = this.size - 1; i >= 0; i--)
      if (f.keyA[i] === key || f.keyB[i] === key) this.remove(i);
  }
  private remove(i: number): void {
    const f = this.data.fields,
      a = f.keyA[i]!,
      b = f.keyB[i]!,
      partners = this.pairs.get(a)!;
    partners.delete(b);
    if (partners.size === 0) this.pairs.delete(a);
    this.data.remove(i);
    if (i < this.size) this.pairs.get(f.keyA[i]!)!.set(f.keyB[i]!, i);
  }
}
