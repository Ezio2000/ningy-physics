import {
  integer,
  nonnegative,
  positive,
  stateRecord,
  stateArray,
  copyStateValue,
  type StateValue,
} from "@ningy/physics-core";
import { checkVector, type Vector3 } from "@ningy/physics-math";
import { ParticleSystem3D, type ParticleId } from "@ningy/physics-particles";
import { DistanceConstraints } from "@ningy/physics-constraints";
import { solveDistances } from "@ningy/physics-solver";

export interface SoftMaterial {
  readonly mass?: number;
  readonly radius?: number;
  readonly compliance?: number;
  readonly bendingCompliance?: number;
  readonly iterations?: number;
}
export interface RopeOptions extends SoftMaterial {
  readonly start: Vector3;
  readonly end: Vector3;
  readonly segments: number;
  readonly pinStart?: boolean;
  readonly pinEnd?: boolean;
}
export interface ClothOptions extends SoftMaterial {
  readonly origin: Vector3;
  readonly columns: number;
  readonly rows: number;
  readonly spacing: number;
  readonly pinTopCorners?: boolean;
}
/** One set of owned vertices and distance constraints inside an independently stepped particle system. */
export class SoftMesh {
  private readonly detach: () => void;
  private disposed = false;
  private constructor(
    private readonly particles: ParticleSystem3D,
    private readonly members: ParticleId[],
    private constraints: DistanceConstraints,
    private readonly passes: number,
  ) {
    this.detach = particles.addStage({
      archive: { kind: "soft-mesh", capture: () => this.snapshot() },
      project: (system, h) =>
        solveDistances(this.constraints, system.index, system.data.fields, h, this.passes),
      removed: (id) => {
        this.constraints.forget(id.index);
        const i = this.members.indexOf(id);
        if (i >= 0) this.members.splice(i, 1);
      },
    });
  }
  get vertices(): readonly ParticleId[] {
    return this.members;
  }
  snapshot(): StateValue {
    return {
      vertices: this.members.map((id) => [id.index, id.generation]),
      iterations: this.passes,
      constraints: this.constraints.captureState(),
    };
  }
  static fromSnapshot(particles: ParticleSystem3D, value: StateValue): SoftMesh {
    const s = stateRecord(value);
    if (typeof s.iterations !== "number") throw new TypeError("Invalid soft body iterations");
    const members = stateArray(s.vertices).map((raw) => {
      const pair = stateArray(raw);
      if (pair.length !== 2 || typeof pair[0] !== "number")
        throw new RangeError("Invalid mesh vertex");
      const id = particles.at(pair[0]);
      if (!id || id.generation !== pair[1]) throw new RangeError("Stale mesh vertex");
      return id;
    });
    const keys = new Set(members.map((id) => id.index));
    if (keys.size !== members.length) throw new Error("Duplicate soft mesh vertex");
    const constraints = new DistanceConstraints();
    constraints.loadState(copyStateValue(s.constraints), (k) => {
      if (!keys.has(k)) throw new RangeError("Invalid soft constraint endpoint");
    });
    return new SoftMesh(
      particles,
      members,
      constraints,
      integer(s.iterations, 1, 256, "iterations"),
    );
  }
  private static build(
    particles: ParticleSystem3D,
    positions: readonly Vector3[],
    edges: readonly (readonly [number, number, number])[],
    fixed: ReadonlySet<number>,
    material: SoftMaterial,
  ): SoftMesh {
    const total = positive(material.mass ?? 1, "total mass"),
      mass = positive(total / positions.length, "vertex mass"),
      radius = positive(material.radius ?? 0.025, "vertex radius");
    positive(1 / mass, "inverse vertex mass");
    const passes = integer(material.iterations ?? 8, 1, 256, "constraint iterations");
    for (const position of positions) checkVector(position, 3, "vertex");
    // Validate topology before taking ownership of particles in the caller's system.
    for (const [a, b] of edges)
      positive(
        Math.hypot(
          positions[a]![0] - positions[b]![0],
          positions[a]![1] - positions[b]![1],
          positions[a]![2] - positions[b]![2],
        ),
        "rest length",
      );
    const vertices = positions.map((position, i) =>
      particles.create({ position, mass, radius, fixed: fixed.has(i) }),
    );
    const constraints = new DistanceConstraints();
    for (const [a, b, compliance] of edges) {
      const p = positions[a]!,
        q = positions[b]!,
        rest = Math.hypot(q[0] - p[0], q[1] - p[1], q[2] - p[2]);
      constraints.create(vertices[a]!.index, vertices[b]!.index, rest, { compliance });
    }
    return new SoftMesh(particles, vertices, constraints, passes);
  }
  get constraintCount(): number {
    return this.constraints.size;
  }
  dispose(): void {
    if (this.disposed) return;
    this.detach();
    this.constraints = new DistanceConstraints();
    for (const id of this.vertices) if (this.particles.has(id)) this.particles.destroy(id);
    this.disposed = true;
  }
  static rope(particles: ParticleSystem3D, o: RopeOptions): SoftMesh {
    checkVector(o.start, 3, "start");
    checkVector(o.end, 3, "end");
    const n = integer(o.segments, 1, 1000000, "segments"),
      compliance = nonnegative(o.compliance ?? 0, "stretch compliance"),
      bend =
        o.bendingCompliance === undefined
          ? undefined
          : nonnegative(o.bendingCompliance, "bending compliance");
    const points: Vector3[] = [],
      edges: [number, number, number][] = [];
    for (let i = 0; i <= n; i++) {
      const t = i / n;
      points.push([
        o.start[0] + t * (o.end[0] - o.start[0]),
        o.start[1] + t * (o.end[1] - o.start[1]),
        o.start[2] + t * (o.end[2] - o.start[2]),
      ]);
      if (i > 0) edges.push([i - 1, i, compliance]);
      if (i > 1 && bend !== undefined) edges.push([i - 2, i, bend]);
    }
    const pins = new Set<number>();
    if (o.pinStart ?? true) pins.add(0);
    if (o.pinEnd) pins.add(n);
    return SoftMesh.build(particles, points, edges, pins, o);
  }
  /** Rectangular cloth in the XY plane. Axial and diagonal edges resist stretch and shear. */
  static cloth(particles: ParticleSystem3D, o: ClothOptions): SoftMesh {
    checkVector(o.origin, 3, "origin");
    const width = integer(o.columns, 2, 65535, "columns"),
      height = integer(o.rows, 2, 65535, "rows"),
      spacing = positive(o.spacing, "spacing");
    const compliance = nonnegative(o.compliance ?? 0, "stretch compliance"),
      bend =
        o.bendingCompliance === undefined
          ? undefined
          : nonnegative(o.bendingCompliance, "bending compliance");
    const points: Vector3[] = [],
      edges: [number, number, number][] = [];
    for (let y = 0; y < height; y++)
      for (let x = 0; x < width; x++) {
        const i = y * width + x;
        points.push([o.origin[0] + spacing * x, o.origin[1] - spacing * y, o.origin[2]]);
        if (x > 0) edges.push([i - 1, i, compliance]);
        if (y > 0) edges.push([i - width, i, compliance]);
        if (x > 0 && y > 0)
          edges.push([i - width - 1, i, compliance], [i - width, i - 1, compliance]);
        if (bend !== undefined) {
          if (x >= 2) edges.push([i - 2, i, bend]);
          if (y >= 2) edges.push([i - 2 * width, i, bend]);
        }
      }
    const pins = new Set<number>();
    if (o.pinTopCorners ?? true) {
      pins.add(0);
      pins.add(width - 1);
    }
    return SoftMesh.build(particles, points, edges, pins, o);
  }
}
