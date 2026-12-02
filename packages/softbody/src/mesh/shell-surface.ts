import {
  copyStateValue,
  integer,
  stateArray,
  stateRecord,
  type StateValue,
} from "@ningy/physics-core";
import { Configuration, type Patch } from "@ningy/physics-config";
import { Vector3, checkVector } from "@ningy/physics-math";
import type { ParticleId, ParticleSystem3D } from "@ningy/physics-particles";
import type { DistanceConstraints } from "@ningy/physics-constraints";
import { shellParameters } from "../material/shell.js";
import { surfaceHinges, bendSurface, type Hinge } from "../constraint/dihedral.js";
import {
  SurfaceContacts,
  type SurfaceTriangle,
  type SurfaceContactOptions,
} from "../collision/surface-contacts.js";
export class ShellSurface {
  readonly configuration = new Configuration(shellParameters, "object");
  private hinges: Hinge[];
  private readonly contacts = new SurfaceContacts();
  private adjacency = new Map<number, Set<number>>();
  constructor(
    private readonly rest: Vector3[],
    private faces: SurfaceTriangle[],
    settings?: Patch<typeof shellParameters>,
  ) {
    for (const p of rest) checkVector(p, 3, "reference vertex");
    for (const t of faces) {
      checkVector(t, 3, "triangle indices");
      for (const i of t) integer(i, 0, rest.length - 1, "triangle index");
      const [a, b, c] = t;
      if (
        Vector3.length(
          Vector3.cross(Vector3.subtract(rest[b]!, rest[a]!), Vector3.subtract(rest[c]!, rest[a]!)),
        ) === 0
      )
        throw new RangeError("Degenerate reference triangle");
    }
    if (settings) this.configuration.update(settings);
    this.hinges = surfaceHinges(rest, faces);
    this.rebuildAdjacency();
  }
  reference(i: number): Vector3 {
    return this.rest[i]!;
  }
  get triangles(): readonly SurfaceTriangle[] {
    return this.faces;
  }
  get hingeCount() {
    return this.configuration.get("bendingCompliance") === "disabled" ? 0 : this.hinges.length;
  }
  private rebuildAdjacency() {
    this.adjacency.clear();
    for (const f of this.faces)
      for (const i of f) {
        let neighbors = this.adjacency.get(i);
        if (!neighbors) {
          neighbors = new Set();
          this.adjacency.set(i, neighbors);
        }
        for (const j of f) neighbors.add(j);
      }
  }
  private rebuild() {
    this.hinges = surfaceHinges(this.rest, this.faces);
    this.rebuildAdjacency();
  }
  forget(i: number): void {
    this.rest.splice(i, 1);
    this.faces = this.faces
      .filter((t) => !t.includes(i))
      .map((t) => t.map((j) => (j > i ? j - 1 : j)) as unknown as SurfaceTriangle);
    this.rebuild();
  }
  forces(
    p: ParticleSystem3D,
    members: readonly ParticleId[],
    constraints: DistanceConstraints,
    dt: number,
  ): boolean {
    let fractured = false;
    const s = this.configuration.resolve(),
      f = p.data.fields,
      edges = constraints.data.fields;
    if (s.plasticRate || s.fractureEnabled) {
      let changed = false;
      for (let i = constraints.size - 1; i >= 0; i--) {
        const a = p.index.rowOf(edges.keyA[i]!),
          b = p.index.rowOf(edges.keyB[i]!),
          length = Math.hypot(f.x[a]! - f.x[b]!, f.y[a]! - f.y[b]!, f.z[a]! - f.z[b]!),
          rest = edges.length[i]!,
          strain = length / rest - 1;
        if (s.fractureEnabled && strain > s.fractureStrain) {
          const u = members.findIndex((v) => v.index === edges.keyA[i]),
            v = members.findIndex((v) => v.index === edges.keyB[i]);
          this.faces = this.faces.filter((t) => !(t.includes(u) && t.includes(v)));
          constraints.eraseRow(i);
          changed = true;
          fractured = true;
        } else if (s.plasticRate && Math.abs(strain) > s.yieldStrain) {
          const target = length / (1 + Math.sign(strain) * Math.min(s.yieldStrain, 0.99));
          edges.length[i] = rest - Math.expm1(-s.plasticRate * dt) * (target - rest);
        }
      }
      if (changed) this.rebuild();
    }
    if (!s.pressure && !s.drag) return fractured;
    for (const t of this.faces) {
      const r = t.map((i) => p.row(members[i]!)),
        a = r[0]!,
        b = r[1]!,
        c = r[2]!,
        area = Vector3.cross(
          [f.x[b]! - f.x[a]!, f.y[b]! - f.y[a]!, f.z[b]! - f.z[a]!],
          [f.x[c]! - f.x[a]!, f.y[c]! - f.y[a]!, f.z[c]! - f.z[a]!],
        ),
        len = Vector3.length(area);
      if (!len) continue;
      const vn =
          ((f.vx[a]! + f.vx[b]! + f.vx[c]!) * area[0] +
            (f.vy[a]! + f.vy[b]! + f.vy[c]!) * area[1] +
            (f.vz[a]! + f.vz[b]! + f.vz[c]!) * area[2]) /
          (3 * len),
        factor = (s.pressure - s.drag * vn * Math.abs(vn)) / 6;
      for (const i of r) {
        f.fx[i] = f.fx[i]! + factor * area[0];
        f.fy[i] = f.fy[i]! + factor * area[1];
        f.fz[i] = f.fz[i]! + factor * area[2];
      }
    }
    return fractured;
  }
  project(p: ParticleSystem3D, members: readonly ParticleId[], dt: number, passes: number): void {
    const settings = this.configuration.resolve();
    if (settings.bendingCompliance !== "disabled")
      bendSurface(p, members, this.hinges, settings.bendingCompliance, dt, passes);
    if (settings.selfCollision) {
      const local = new Map(members.map((p, i) => [p.index, i]));
      this.contacts.solve(
        p,
        members,
        this.faces,
        p,
        { thickness: settings.thickness },
        (key, t) => {
          const i = local.get(key);
          return i === undefined || t.some((v) => this.adjacency.get(i)?.has(v));
        },
      );
    }
  }
  couple(
    p: ParticleSystem3D,
    members: readonly ParticleId[],
    other: ParticleSystem3D,
    options: SurfaceContactOptions,
  ): number {
    if (p === other) throw new Error("Use self collision for the same particle group");
    return this.contacts.solve(p, members, this.faces, other, options);
  }
  capture(): StateValue {
    return copyStateValue({
      rest: this.rest,
      faces: this.faces,
      configuration: this.configuration.snapshot(),
    });
  }
  static restore(value: unknown): ShellSurface {
    const s = stateRecord(value);
    if (s.bend !== undefined && s.bend !== null && typeof s.bend !== "number")
      throw new TypeError("Invalid saved bend compliance");
    const surf = new ShellSurface(
      (stateArray(s.rest) as readonly Vector3[]).map((v) => [...v] as Vector3),
      (stateArray(s.faces) as readonly SurfaceTriangle[]).map((t) => [...t] as SurfaceTriangle),
    );
    surf.configuration.restore(s.configuration);
    if (typeof s.bend === "number") surf.configuration.update({ bendingCompliance: s.bend });
    return surf;
  }
}
