import { integer, stateArray, stateRecord, type StateValue } from "@ningy/physics-core";
import type { DistanceConstraints } from "@ningy/physics-constraints";
import type { ParticleId } from "@ningy/physics-particles";
import { Vector3 } from "@ningy/physics-math";
import { shellParameters, type ShellSettings } from "../material/shell.js";
import type { ShellSurface } from "./shell-surface.js";
type Role = 0 | 1 | 2;
export const stretch = 0,
  shear = 1,
  bending = 2;
export type MeshEdge = readonly [number, number, Role];
type Tuning = Pick<ShellSettings, "stretchCompliance" | "shearCompliance" | "bendingCompliance">;
export function edgeCompliance(role: Role, s: Tuning): number {
  if (role === stretch) return s.stretchCompliance;
  if (role === shear)
    return s.shearCompliance === "stretch" ? s.stretchCompliance : s.shearCompliance;
  if (s.bendingCompliance === "disabled") throw new RangeError("Bending edge is disabled");
  return s.bendingCompliance;
}
const key = (a: number, b: number) => Math.min(a, b) + "/" + Math.max(a, b);
/** Roles are indexed by constraint slot, which survives dense-row compaction. */
export class MeshEdgeMaterials {
  private prior: Tuning;
  constructor(
    readonly rope: boolean,
    private readonly roles: Role[],
    s: Tuning,
  ) {
    this.prior = s;
  }
  apply(
    batch: DistanceConstraints,
    s: ShellSettings,
    members: readonly ParticleId[],
    surface: ShellSurface,
  ): void {
    const old = this.prior;
    if (
      old.stretchCompliance === s.stretchCompliance &&
      old.shearCompliance === s.shearCompliance &&
      old.bendingCompliance === s.bendingCompliance
    )
      return;
    const f = batch.data.fields,
      slots = batch.slotsInUse();
    for (let i = slots.length - 1; i >= 0; i--) {
      const role = this.roles[slots[i]!]!;
      if (role === bending && s.bendingCompliance === "disabled") {
        batch.eraseRow(i);
        continue;
      }
      f.compliance[i] = edgeCompliance(role, s);
    }
    if (this.rope && old.bendingCompliance === "disabled" && s.bendingCompliance !== "disabled") {
      const index = new Map(members.map((v, i) => [v.index, i])),
        previous = this.predecessors(batch);
      for (const [b, mid] of previous) {
        const a = previous.get(mid);
        if (a === undefined) continue;
        const distance = Vector3.length(
          Vector3.subtract(surface.reference(index.get(a)!), surface.reference(index.get(b)!)),
        );
        const id = batch.create(a, b, distance, { compliance: s.bendingCompliance });
        this.roles[id.index] = bending;
      }
    }
    this.prior = s;
  }
  private predecessors(batch: DistanceConstraints) {
    const f = batch.data.fields,
      slots = batch.slotsInUse(),
      previous = new Map<number, number>();
    for (let i = 0; i < slots.length; i++)
      if (this.roles[slots[i]!] === stretch) previous.set(f.keyB[i]!, f.keyA[i]!);
    return previous;
  }
  /** A spanning bend must disappear when its middle vertex or either supporting stretch edge tears. */
  prune(batch: DistanceConstraints): void {
    if (!this.rope || this.prior.bendingCompliance === "disabled") return;
    const f = batch.data.fields,
      slots = batch.slotsInUse(),
      previous = this.predecessors(batch);
    for (let i = slots.length - 1; i >= 0; i--) {
      if (this.roles[slots[i]!] !== bending) continue;
      const mid = previous.get(f.keyB[i]!);
      if (mid === undefined || previous.get(mid) !== f.keyA[i]) batch.eraseRow(i);
    }
  }
  capture(batch: DistanceConstraints): StateValue {
    return {
      rope: this.rope,
      roles: batch.slotsInUse().map((i) => this.roles[i]!),
      applied: {
        stretchCompliance: this.prior.stretchCompliance,
        shearCompliance: this.prior.shearCompliance,
        bendingCompliance: this.prior.bendingCompliance,
      },
    };
  }
  static restore(raw: unknown, batch: DistanceConstraints): MeshEdgeMaterials {
    const s = stateRecord(raw),
      roles: Role[] = [],
      data = stateArray(s.roles),
      slots = batch.slotsInUse(),
      v = stateRecord(s.applied);
    if (typeof s.rope !== "boolean" || slots.length !== data.length)
      throw new RangeError("Invalid elastic edge materials");
    slots.forEach((id, i) => {
      const r = data[i];
      if (typeof r !== "number") throw new TypeError("Invalid edge role");
      const role = integer(r, 0, 2, "edge role") as Role;
      if (
        (s.rope && role === shear) ||
        (!s.rope && role === bending) ||
        (role === bending && v.bendingCompliance === "disabled")
      )
        throw new RangeError("Edge role conflicts with material topology");
      roles[id] = role;
    });
    return new MeshEdgeMaterials(s.rope, roles, {
      stretchCompliance: shellParameters.stretchCompliance.parse(v.stretchCompliance),
      shearCompliance: shellParameters.shearCompliance.parse(v.shearCompliance),
      bendingCompliance: shellParameters.bendingCompliance.parse(v.bendingCompliance),
    });
  }
  /** Old archives kept actual edge compliance and reference geometry, but did not label the constraint families. */
  static migrate(
    batch: DistanceConstraints,
    members: readonly ParticleId[],
    surface: ShellSurface,
    passes: number,
  ): MeshEdgeMaterials {
    const f = batch.data.fields,
      slots = batch.slotsInUse(),
      indices = new Map(members.map((v, i) => [v.index, i])),
      faceEdges = new Set<string>();
    for (const [a, b, c] of surface.triangles) {
      faceEdges.add(key(a, b));
      faceEdges.add(key(b, c));
      faceEdges.add(key(a, c));
    }
    const a = surface.reference(0),
      d =
        members.length > 1
          ? Vector3.subtract(surface.reference(members.length - 1), a)
          : ([0, 0, 0] as const);
    const rope =
      !surface.triangles.length &&
      members.every(
        (_, i) =>
          Vector3.length(Vector3.cross(d, Vector3.subtract(surface.reference(i), a))) <=
          1e-10 * Math.max(1, Vector3.length(d)),
      );
    const cloth =
      !!faceEdges.size &&
      slots.some((_, i) => !faceEdges.has(key(indices.get(f.keyA[i]!)!, indices.get(f.keyB[i]!)!)));
    const roles: Role[] = [],
      values: number[] = [];
    for (let i = 0; i < slots.length; i++) {
      const l = indices.get(f.keyA[i]!)!,
        r = indices.get(f.keyB[i]!)!,
        u = surface.reference(l),
        v = surface.reference(r);
      const role =
        rope && Math.abs(l - r) === 2
          ? bending
          : cloth && u[0] !== v[0] && u[1] !== v[1]
            ? shear
            : stretch;
      roles[slots[i]!] = role;
      values[role] ??= f.compliance[i]!;
    }
    surface.configuration.update({
      stretchCompliance: values[stretch] ?? 0,
      shearCompliance: values[shear] ?? "stretch",
      iterations: passes,
      ...(values[bending] === undefined ? {} : { bendingCompliance: values[bending] }),
    });
    return new MeshEdgeMaterials(rope, roles, surface.configuration.resolve());
  }
}
