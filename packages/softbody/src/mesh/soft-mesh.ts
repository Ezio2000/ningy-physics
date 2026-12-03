import {
  MeshEdgeMaterials,
  edgeCompliance,
  stretch,
  shear,
  bending,
  type MeshEdge,
} from "./edge-materials.js";
import { ShellSurface } from "./shell-surface.js";
import type { Patch } from "@ningy/physics-config";
import { shellParameters } from "../material/shell.js";
import type { SurfaceTriangle, SurfaceContactOptions } from "../collision/surface-contacts.js";
import {
  integer,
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
  readonly name?: string;
  readonly shearCompliance?: number;
  readonly settings?: Patch<typeof shellParameters>;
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
    readonly particles: ParticleSystem3D,
    private readonly members: ParticleId[],
    private constraints: DistanceConstraints,
    private readonly materials: MeshEdgeMaterials,
    private readonly shell: ShellSurface,
    readonly name: string,
  ) {
    this.detach = particles.addStage({
      resource: { name, value: this },
      archive: { kind: "soft-mesh", capture: () => this.snapshot() },
      forces: (p, h) => {
        this.applyMaterials();
        if (this.shell.forces(p, this.members, this.constraints, h))
          this.materials.prune(this.constraints);
      },
      project: (system, h) => {
        const settings = this.applyMaterials();
        solveDistances(this.constraints, system.index, system.data.fields, h, settings.iterations);
        this.shell.project(system, this.members, h, settings.iterations);
      },
      removed: (id) => {
        this.constraints.forget(id.index);
        const i = this.members.indexOf(id);
        if (i >= 0) {
          this.members.splice(i, 1);
          this.shell.forget(i);
          this.materials.prune(this.constraints);
        }
      },
    });
  }
  private applyMaterials() {
    const s = this.shell.configuration.resolve();
    this.materials.apply(this.constraints, s, this.members, this.shell);
    return s;
  }
  get vertices(): readonly ParticleId[] {
    return this.members;
  }
  get surface(): readonly SurfaceTriangle[] {
    return this.shell.triangles;
  }
  get configuration() {
    return this.shell.configuration;
  }
  couple(other: ParticleSystem3D, options: SurfaceContactOptions = {}): number {
    return this.shell.couple(this.particles, this.members, other, options);
  }
  snapshot(): StateValue {
    return {
      name: this.name,
      surface: this.shell.capture(),
      vertices: this.members.map((id) => [id.index, id.generation]),
      version: 2,
      edgeMaterials: this.materials.capture(this.constraints),
      constraints: this.constraints.captureState(),
    };
  }
  static fromSnapshot(particles: ParticleSystem3D, value: StateValue): SoftMesh {
    const s = stateRecord(value);
    if (s.version !== undefined && s.version !== 2)
      throw new RangeError("Unknown surface archive version");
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
    const shell =
      s.surface === undefined
        ? new ShellSurface(
            members.map((id) => particles.state(id).position),
            [],
          )
        : ShellSurface.restore(s.surface);
    let materials: MeshEdgeMaterials;
    if (s.version === 2) materials = MeshEdgeMaterials.restore(s.edgeMaterials, constraints);
    else {
      if (typeof s.iterations !== "number")
        throw new TypeError("Invalid saved shell iteration count");
      materials = MeshEdgeMaterials.migrate(
        constraints,
        members,
        shell,
        integer(s.iterations, 1, 256, "iterations"),
      );
    }
    return new SoftMesh(
      particles,
      members,
      constraints,
      materials,
      shell,
      particles.stageName("mesh/", typeof s.name === "string" ? s.name : undefined),
    );
  }
  private static build(
    particles: ParticleSystem3D,
    positions: readonly Vector3[],
    edges: readonly MeshEdge[],
    fixed: ReadonlySet<number>,
    material: SoftMaterial,
    faces: SurfaceTriangle[] = [],
    rope = false,
  ): SoftMesh {
    const name = particles.stageName("mesh/", material.name),
      shell = new ShellSurface(
        positions.map((v) => [...v] as Vector3),
        faces,
        {
          stretchCompliance: material.compliance ?? 0,
          shearCompliance: material.shearCompliance ?? "stretch",
          bendingCompliance: material.bendingCompliance ?? "disabled",
          iterations: material.iterations ?? 8,
          ...material.settings,
        },
      );
    const total = positive(material.mass ?? 1, "total mass"),
      mass = positive(total / positions.length, "vertex mass"),
      radius = positive(material.radius ?? 0.025, "vertex radius");
    positive(1 / mass, "inverse vertex mass");
    const settings = shell.configuration.resolve();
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
    if (particles.data.precision !== "float64") {
      for (const position of positions)
        for (const [i, k] of (["x", "y", "z"] as const).entries())
          particles.data.assertRepresentable(k, position[i]!);
      particles.data.assertRepresentable("mass", mass, true);
      particles.data.assertRepresentable("invMass", 1 / mass, true);
      particles.data.assertRepresentable("radius", radius, true);
    }
    particles.data.ensureAdditional(positions.length);
    const vertices = positions.map((position, i) =>
      particles.create({ position, mass, radius, fixed: fixed.has(i) }),
    );
    const constraints = new DistanceConstraints(),
      roles: (0 | 1 | 2)[] = [];
    for (const [a, b, role] of edges) {
      const p = positions[a]!,
        q = positions[b]!,
        rest = Math.hypot(q[0] - p[0], q[1] - p[1], q[2] - p[2]);
      const id = constraints.create(vertices[a]!.index, vertices[b]!.index, rest, {
        compliance: edgeCompliance(role, settings),
      });
      roles[id.index] = role;
    }
    return new SoftMesh(
      particles,
      vertices,
      constraints,
      new MeshEdgeMaterials(rope, roles, settings),
      shell,
      name,
    );
  }
  get constraintCount(): number {
    return this.constraints.size + this.shell.hingeCount;
  }
  dispose(): void {
    if (this.disposed) return;
    this.detach();
    this.constraints = new DistanceConstraints();
    for (const id of this.vertices) if (this.particles.has(id)) this.particles.destroy(id);
    this.disposed = true;
  }
  /** Build an oriented triangulated membrane using its unique stretch edges and shared dihedral hinges. */
  static fromTriangles(
    particles: ParticleSystem3D,
    options: SoftMaterial & {
      readonly positions: readonly Vector3[];
      readonly triangles: readonly SurfaceTriangle[];
      readonly pinned?: readonly number[];
    },
  ): SoftMesh {
    if (!options.triangles.length) throw new RangeError("Surface requires triangles");
    const faces = options.triangles.map((t) => [...t] as SurfaceTriangle),
      edges = new Map<string, MeshEdge>();
    for (const t of faces)
      for (let i = 0; i < 3; i++) {
        const a = t[i]!,
          b = t[(i + 1) % 3]!;
        edges.set(Math.min(a, b) + "/" + Math.max(a, b), [a, b, stretch]);
      }
    const pins = new Set(options.pinned);
    for (const i of pins) integer(i, 0, options.positions.length - 1, "pinned vertex");
    return SoftMesh.build(particles, options.positions, [...edges.values()], pins, options, faces);
  }
  static rope(particles: ParticleSystem3D, o: RopeOptions): SoftMesh {
    checkVector(o.start, 3, "start");
    checkVector(o.end, 3, "end");
    const n = integer(o.segments, 1, 1000000, "segments"),
      bend = o.settings?.bendingCompliance ?? o.bendingCompliance ?? "disabled";
    const points: Vector3[] = [],
      edges: MeshEdge[] = [];
    for (let i = 0; i <= n; i++) {
      const t = i / n;
      points.push([
        o.start[0] + t * (o.end[0] - o.start[0]),
        o.start[1] + t * (o.end[1] - o.start[1]),
        o.start[2] + t * (o.end[2] - o.start[2]),
      ]);
      if (i > 0) edges.push([i - 1, i, stretch]);
      if (i > 1 && bend !== "disabled") edges.push([i - 2, i, bending]);
    }
    const pins = new Set<number>();
    if (o.pinStart ?? true) pins.add(0);
    if (o.pinEnd) pins.add(n);
    return SoftMesh.build(particles, points, edges, pins, o, [], true);
  }
  /** Rectangular cloth in the XY plane. Axial and diagonal edges resist stretch and shear. */
  static cloth(particles: ParticleSystem3D, o: ClothOptions): SoftMesh {
    checkVector(o.origin, 3, "origin");
    const width = integer(o.columns, 2, 65535, "columns"),
      height = integer(o.rows, 2, 65535, "rows"),
      spacing = positive(o.spacing, "spacing");
    const faces: SurfaceTriangle[] = [];
    const points: Vector3[] = [],
      edges: MeshEdge[] = [];
    for (let y = 0; y < height; y++)
      for (let x = 0; x < width; x++) {
        const i = y * width + x;
        points.push([o.origin[0] + spacing * x, o.origin[1] - spacing * y, o.origin[2]]);
        if (x > 0) edges.push([i - 1, i, stretch]);
        if (y > 0) edges.push([i - width, i, stretch]);
        if (x > 0 && y > 0) {
          edges.push([i - width - 1, i, shear], [i - width, i - 1, shear]);
          faces.push([i - width - 1, i - 1, i], [i - width - 1, i, i - width]);
        }
      }
    const pins = new Set<number>();
    if (o.pinTopCorners ?? true) {
      pins.add(0);
      pins.add(width - 1);
    }
    return SoftMesh.build(particles, points, edges, pins, o, faces);
  }
}
