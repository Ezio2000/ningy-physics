import {
  copyStateValue,
  positive,
  stateArray,
  stateRecord,
  type StateValue,
} from "@ningy/physics-core";
import { checkVector, type Symmetric3 } from "@ningy/physics-math";
import { validateInertia3D } from "@ningy/physics-dynamics";
export interface MassTuning<V, I> {
  readonly mass?: number;
  readonly density?: number;
  readonly centerOfMass?: V;
  readonly inertia?: I | number;
}
export const massKeys = ["mass", "density", "centerOfMass", "inertia"] as const;
type MassKey = (typeof massKeys)[number];
export function extractMass<V, I>(v: MassTuning<V, I>): MassTuning<V, I> {
  return Object.fromEntries(massKeys.flatMap((k) => (v[k] === undefined ? [] : [[k, v[k]]])));
}
function combine<V, I>(old: MassTuning<V, I>, patch: MassTuning<V, I>): MassTuning<V, I> {
  if (patch.mass === undefined && patch.density === undefined) return { ...old, ...patch };
  const without = { ...old };
  delete without.mass;
  delete without.density;
  return { ...without, ...patch };
}
/** Mass and density select alternative mass sources. Center and inertia can inherit independently. */
export class MassLayers<V extends readonly number[], I> {
  private groups = new Map<string, MassTuning<V, I>>();
  private locals = new Map<number, MassTuning<V, I>>();
  private material = new Set<number>();
  constructor(private readonly dimension: number) {}
  checked(value: MassTuning<V, I>): MassTuning<V, I> {
    const p = extractMass(value);
    if (p.mass !== undefined && p.density !== undefined)
      throw new RangeError("Specify mass or density");
    if (p.mass !== undefined) positive(p.mass, "mass");
    if (p.density !== undefined) positive(p.density, "density");
    if (p.centerOfMass !== undefined) checkVector(p.centerOfMass, this.dimension, "center of mass");
    if (p.inertia !== undefined) {
      if (typeof p.inertia === "number") positive(p.inertia, "inertia");
      else if (this.dimension === 3) validateInertia3D(p.inertia as Symmetric3);
      else throw new TypeError("Planar inertia must be scalar");
    }
    return copyStateValue(p) as MassTuning<V, I>;
  }
  inGroup(name: string | undefined): MassTuning<V, I> {
    return name ? (this.groups.get(name) ?? {}) : {};
  }
  forBody(key: number): MassTuning<V, I> {
    return this.locals.get(key) ?? {};
  }
  hasGroup(name: string | undefined): boolean {
    return name !== undefined && this.groups.has(name);
  }
  setGroup(name: string, p: MassTuning<V, I>): void {
    if (Object.keys(p).length) this.groups.set(name, p);
    else this.groups.delete(name);
  }
  setBody(k: number, p: MassTuning<V, I>): void {
    if (Object.keys(p).length) this.locals.set(k, p);
    else this.locals.delete(k);
  }
  inherit(
    k: number,
    group: MassTuning<V, I>,
    local = this.forBody(k),
    useMaterial = this.material.has(k),
  ): MassTuning<V, I> {
    const p = combine(group, local);
    if (!useMaterial) return p;
    const next = { ...p };
    delete next.mass;
    delete next.density;
    return next;
  }
  update(base: MassTuning<V, I>, raw: MassTuning<V, I>) {
    return combine(base, this.checked(raw));
  }
  without(base: MassTuning<V, I>, keys: readonly MassKey[]): MassTuning<V, I> {
    return Object.fromEntries(Object.entries(base).filter(([k]) => !keys.includes(k as MassKey)));
  }
  prefersMaterial(key: number): boolean {
    return this.material.has(key);
  }
  materialSource(key: number, use: boolean): void {
    if (use) this.material.add(key);
    else this.material.delete(key);
  }
  forget(key: number): void {
    this.locals.delete(key);
    this.material.delete(key);
  }
  capture(): StateValue {
    return copyStateValue({
      groups: [...this.groups],
      locals: [...this.locals],
      material: [...this.material],
    });
  }
  restore(raw: unknown, validBody: (k: number) => void, validGroup: (s: string) => void): void {
    const s = stateRecord(raw);
    for (const row of stateArray(s.groups)) {
      const [name, p] = stateArray(row);
      if (typeof name !== "string" || this.groups.has(name))
        throw new RangeError("Invalid mass group");
      validGroup(name);
      this.setGroup(name, this.checked(stateRecord(p)));
    }
    for (const row of stateArray(s.locals)) {
      const [key, p] = stateArray(row);
      if (typeof key !== "number" || this.locals.has(key))
        throw new RangeError("Invalid mass override");
      validBody(key);
      this.setBody(key, this.checked(stateRecord(p)));
    }
    for (const k of stateArray(s.material)) {
      if (typeof k !== "number" || this.material.has(k))
        throw new RangeError("Invalid material mass override");
      validBody(k);
      this.material.add(k);
    }
  }
}
