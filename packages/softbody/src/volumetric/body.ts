import {
  integer,
  positive,
  stateRecord,
  stateArray,
  copyStateValue,
  type StateValue,
} from "@ningy/physics-core";
import { Configuration, type Patch } from "@ningy/physics-config";
import { Vector3, checkVector } from "@ningy/physics-math";
import type { ParticleSystem3D, ParticleId } from "@ningy/physics-particles";
import {
  TetRest,
  TetraElasticity,
  determinant,
  tetMatrix,
  type Tet,
  type TetPoints,
} from "../fem/tetrahedron.js";
import { TetraProjection } from "../constraint/volume.js";
import {
  SurfaceContacts,
  type SurfaceTriangle,
  type SurfaceContactOptions,
} from "../collision/surface-contacts.js";
import { deformableParameters, type DeformableSettings } from "../material/deformable.js";
export interface TetrahedralOptions {
  readonly name?: string;
  readonly vertices: readonly Vector3[];
  readonly cells: readonly Tet[];
  readonly pinned?: readonly number[];
  readonly density?: number;
  readonly radius?: number;
  readonly settings?: Patch<typeof deformableParameters>;
}
interface Element {
  nodes: Tet;
  rest: TetRest;
  lambda: Float64Array;
  active: boolean;
}
const facesOf = [
  [1, 2, 3],
  [0, 3, 2],
  [0, 1, 3],
  [0, 2, 1],
] as const;
function elements(points: readonly Vector3[], cells: readonly Tet[]): Element[] {
  if (points.length < 4 || !cells.length) throw new RangeError("Expected a tetrahedral mesh");
  for (const p of points) checkVector(p, 3, "vertex");
  const matrix = new Float64Array(9),
    seen = new Set<string>();
  return cells.map((raw) => {
    checkVector(raw, 4, "tetrahedron");
    for (const i of raw) integer(i, 0, points.length - 1, "vertex index");
    const signature = [...raw].sort((a, b) => a - b).join("/");
    if (seen.has(signature)) throw new RangeError("Duplicate tetrahedron");
    seen.add(signature);
    let nodes: Tet = [...raw];
    const positions = (n: Tet) => n.map((i) => points[i]!) as unknown as TetPoints;
    tetMatrix(positions(nodes).flat(), matrix);
    if (determinant(matrix) < 0) nodes = [raw[0], raw[2], raw[1], raw[3]];
    return {
      nodes,
      rest: new TetRest(positions(nodes)),
      lambda: new Float64Array(7),
      active: true,
    };
  });
}
function boundary(cells: readonly Element[]): SurfaceTriangle[] {
  const map = new Map<string, SurfaceTriangle | undefined>();
  for (const element of cells)
    if (element.active) {
      for (const [i, j, k] of facesOf) {
        const tri: SurfaceTriangle = [element.nodes[i], element.nodes[j], element.nodes[k]],
          key = [...tri].sort((a, b) => a - b).join("/");
        if (!map.has(key)) {
          map.set(key, tri);
          continue;
        }
        const twin = map.get(key);
        if (!twin || twin[(twin.indexOf(tri[0]) + 1) % 3] === tri[1])
          throw new RangeError("Non-manifold tetrahedral face");
        map.set(key, undefined);
      }
    }
  return [...map.values()].filter((t): t is SurfaceTriangle => !!t);
}
/** Volumetric body with lumped particle mass, oriented tetrahedral topology and a selectable constitutive model. */
export class TetrahedralBody {
  readonly configuration: Configuration<typeof deformableParameters>;
  private readonly kernel = new TetraElasticity();
  private readonly constraints = new TetraProjection();
  private readonly interactions = new SurfaceContacts();
  private readonly rows = new Int32Array(4);
  private readonly x = new Float64Array(12);
  private readonly inv = new Float64Array(4);
  private readonly mass = new Float64Array(4);
  private readonly matrix = new Float64Array(9);
  private readonly detach: () => void;
  private exposed: SurfaceTriangle[];
  private neighbors = new Map<number, Set<number>>();
  private disposed = false;
  private constructor(
    readonly particles: ParticleSystem3D,
    private readonly points: readonly Vector3[],
    private readonly members: (ParticleId | undefined)[],
    private readonly cells: Element[],
    config: Configuration<typeof deformableParameters>,
    readonly name: string,
  ) {
    this.configuration = config;
    this.exposed = boundary(cells);
    this.updateNeighbors();
    this.detach = particles.addStage({
      resource: { name, value: this },
      archive: { kind: "tetrahedral", capture: () => this.snapshot() },
      forces: (_, h) => this.accumulate(h),
      project: (_, h) => this.project(h),
      removed: (id) => {
        const i = this.members.indexOf(id);
        if (i < 0) return;
        this.members[i] = undefined;
        for (const e of this.cells) if (e.nodes.includes(i)) e.active = false;
        this.refreshSurface();
      },
    });
  }
  static create(particles: ParticleSystem3D, o: TetrahedralOptions): TetrahedralBody {
    const name = particles.stageName("volume/", o.name);
    const cells = elements(o.vertices, o.cells);
    boundary(cells);
    const density = positive(o.density ?? 1000, "density"),
      radius = positive(o.radius ?? 0.025, "radius");
    const pinned = new Set(o.pinned ?? []);
    for (const i of pinned) integer(i, 0, o.vertices.length - 1, "pinned vertex");
    const masses = new Float64Array(o.vertices.length);
    for (const c of cells)
      for (const i of c.nodes) masses[i] = masses[i]! + (density * c.rest.volume) / 4;
    for (const m of masses) {
      positive(m, "vertex lumped mass");
      positive(1 / m, "inverse lumped mass");
    }
    const config = new Configuration(deformableParameters, "object");
    if (o.settings) config.update(o.settings);
    const vertices = o.vertices.map((v) => [...v] as Vector3),
      members: ParticleId[] = [];
    try {
      for (let i = 0; i < vertices.length; i++)
        members.push(
          particles.create({
            position: vertices[i]!,
            mass: masses[i]!,
            radius,
            fixed: pinned.has(i),
          }),
        );
      return new TetrahedralBody(particles, vertices, members, cells, config, name);
    } catch (error) {
      for (const id of members) if (particles.has(id)) particles.destroy(id);
      throw error;
    }
  }
  get vertices(): readonly (ParticleId | undefined)[] {
    return this.members;
  }
  get surface(): readonly SurfaceTriangle[] {
    return this.exposed;
  }
  get liveElements(): number {
    return this.cells.reduce((n, e) => n + Number(e.active), 0);
  }
  private refreshSurface(): void {
    this.exposed = boundary(this.cells);
    this.updateNeighbors();
  }
  private updateNeighbors(): void {
    this.neighbors.clear();
    for (const c of this.cells)
      if (c.active)
        for (const i of c.nodes) {
          const key = this.members[i]!.index;
          let adj = this.neighbors.get(key);
          if (!adj) {
            adj = new Set();
            this.neighbors.set(key, adj);
          }
          for (const j of c.nodes) adj.add(j);
        }
  }
  private gather(c: Element): void {
    const f = this.particles.data.fields;
    for (let i = 0; i < 4; i++) {
      const row = this.particles.row(this.members[c.nodes[i]!]!);
      this.rows[i] = row;
      this.x[3 * i] = f.x[row]!;
      this.x[3 * i + 1] = f.y[row]!;
      this.x[3 * i + 2] = f.z[row]!;
      this.inv[i] = f.invMass[row]!;
      this.mass[i] = f.mass[row]!;
    }
  }
  private scatter(h: number): void {
    const f = this.particles.data.fields,
      x = this.x;
    for (let i = 0; i < 4; i++) {
      const row = this.rows[i]!,
        at = 3 * i;
      f.vx[row] = f.vx[row]! + (x[at]! - f.x[row]!) / h;
      f.vy[row] = f.vy[row]! + (x[at + 1]! - f.y[row]!) / h;
      f.vz[row] = f.vz[row]! + (x[at + 2]! - f.z[row]!) / h;
      f.x[row] = x[at]!;
      f.y[row] = x[at + 1]!;
      f.z[row] = x[at + 2]!;
    }
  }
  private forces(g: Float64Array): void {
    const f = this.particles.data.fields;
    for (let i = 0; i < 4; i++) {
      const r = this.rows[i]!;
      f.fx[r] = f.fx[r]! + g[3 * i]!;
      f.fy[r] = f.fy[r]! + g[3 * i + 1]!;
      f.fz[r] = f.fz[r]! + g[3 * i + 2]!;
    }
  }
  private springs(c: Element, s: DeformableSettings): void {
    const f = this.particles.data.fields,
      x = this.x,
      dm = c.rest.dm;
    for (let a = 0; a < 3; a++)
      for (let b = a + 1; b < 4; b++) {
        const i = this.rows[a]!,
          j = this.rows[b]!,
          dx = x[3 * b]! - x[3 * a]!,
          dy = x[3 * b + 1]! - x[3 * a + 1]!,
          dz = x[3 * b + 2]! - x[3 * a + 2]!,
          len = Math.hypot(dx, dy, dz);
        if (!len) continue;
        const rx = dm[b - 1]! - (a ? dm[a - 1]! : 0),
          ry = dm[b + 2]! - (a ? dm[a + 2]! : 0),
          rz = dm[b + 5]! - (a ? dm[a + 5]! : 0),
          l0 = Math.hypot(rx, ry, rz),
          speed =
            ((f.vx[j]! - f.vx[i]!) * dx + (f.vy[j]! - f.vy[i]!) * dy + (f.vz[j]! - f.vz[i]!) * dz) /
            len;
        const force = (s.springStiffness * (len - l0) + s.damping * speed) / len;
        f.fx[i] = f.fx[i]! + dx * force;
        f.fy[i] = f.fy[i]! + dy * force;
        f.fz[i] = f.fz[i]! + dz * force;
        f.fx[j] = f.fx[j]! - dx * force;
        f.fy[j] = f.fy[j]! - dy * force;
        f.fz[j] = f.fz[j]! - dz * force;
      }
  }
  private accumulate(dt: number): void {
    const s = this.configuration.resolve(),
      k = this.kernel;
    let changed = false;
    for (const c of this.cells)
      if (c.active) {
        this.gather(c);
        const stress = s.method === "fem" || s.fractureEnabled || s.plasticRate > 0;
        if (stress) {
          k.evaluate(c.rest, this.x, s.youngModulus, s.poissonRatio);
          if (s.fractureEnabled && k.strain > s.fractureStrain) {
            c.active = false;
            changed = true;
            continue;
          }
          if (s.plasticRate && k.strain > s.yieldStrain && k.jacobian > 0) {
            c.rest.flow(
              k.f,
              k.rotation,
              -Math.expm1(-s.plasticRate * dt) * (1 - s.yieldStrain / k.strain),
            );
            k.evaluate(c.rest, this.x, s.youngModulus, s.poissonRatio);
          }
          if (s.method === "fem") this.forces(k.gradients);
        }
        if (s.method === "mass-spring") this.springs(c, s);
        if (s.pressure) {
          if (!stress) k.kinematics(c.rest, this.x);
          k.nodalGradients(k.cofactor, c.rest.inverse, s.pressure * c.rest.volume);
          this.forces(k.gradients);
        }
      }
    if (changed) this.refreshSurface();
    if (s.drag) {
      const f = this.particles.data.fields;
      for (const id of this.members)
        if (id) {
          const r = this.particles.row(id),
            scale = s.drag * f.mass[r]!;
          f.fx[r] = f.fx[r]! - scale * f.vx[r]!;
          f.fy[r] = f.fy[r]! - scale * f.vy[r]!;
          f.fz[r] = f.fz[r]! - scale * f.vz[r]!;
        }
    }
  }
  private project(dt: number): void {
    const s = this.configuration.resolve();
    if (s.method === "xpbd" || s.method === "pbd" || s.method === "shape-matching") {
      const stiffness = 1 - (1 - s.stiffness) ** (1 / s.iterations);
      for (const c of this.cells) c.lambda.fill(0);
      for (let pass = 0; pass < s.iterations; pass++)
        for (const c of this.cells)
          if (c.active) {
            this.gather(c);
            if (s.method === "shape-matching")
              this.constraints.match(c.rest, this.x, this.mass, this.inv, stiffness);
            else this.constraints.project(c.rest, this.x, this.inv, c.lambda, dt, s, stiffness);
            this.scatter(dt);
          }
    }
    if (s.selfCollision)
      this.interactions.solve(
        this.particles,
        this.members,
        this.exposed,
        this.particles,
        { thickness: s.collisionThickness },
        (key, t) => {
          const neighbors = this.neighbors.get(key);
          return !neighbors || t.some((i) => neighbors.has(i));
        },
      );
  }
  /** Resolve a second particle group against the continuous triangles of this body's exterior. */
  couple(other: ParticleSystem3D, options: SurfaceContactOptions = {}): number {
    if (other === this.particles)
      throw new RangeError("Use the self collision material setting for the same particle group");
    return this.interactions.solve(this.particles, this.members, this.exposed, other, options);
  }
  volume(): number {
    let v = 0;
    for (const c of this.cells)
      if (c.active) {
        this.gather(c);
        tetMatrix(this.x, this.matrix);
        v += determinant(this.matrix) / 6;
      }
    return v;
  }
  elasticEnergy(): number {
    const s = this.configuration.resolve();
    let energy = 0;
    for (const c of this.cells)
      if (c.active) {
        this.gather(c);
        this.kernel.evaluate(c.rest, this.x, s.youngModulus, s.poissonRatio);
        energy += this.kernel.energy;
      }
    return energy;
  }
  snapshot(): StateValue {
    return copyStateValue({
      name: this.name,
      points: this.points,
      members: this.members.map((p) => (p ? [p.index, p.generation] : null)),
      cells: this.cells.map((c) => ({ nodes: c.nodes, dm: [...c.rest.dm], active: c.active })),
      configuration: this.configuration.snapshot(),
    });
  }
  static fromSnapshot(particles: ParticleSystem3D, value: StateValue): TetrahedralBody {
    const s = stateRecord(value),
      points = stateArray(s.points) as readonly Vector3[],
      raw = stateArray(s.cells).map((e) => stateRecord(e)),
      cells = elements(
        points,
        raw.map((e) => stateArray(e.nodes) as Tet),
      ),
      members = stateArray(s.members).map((v) => {
        if (v === null) return undefined;
        const id = stateArray(v);
        if (id.length !== 2 || typeof id[0] !== "number")
          throw new TypeError("Invalid deformable particle reference");
        const handle = particles.at(id[0]);
        if (!handle || handle.generation !== id[1]) throw new RangeError("Stale deformable vertex");
        return handle;
      });
    if (
      members.length !== points.length ||
      new Set(members.filter(Boolean)).size !== members.filter(Boolean).length
    )
      throw new RangeError("Invalid volume vertex list");
    for (let i = 0; i < cells.length; i++) {
      const e = raw[i]!,
        c = cells[i]!;
      if (typeof e.active !== "boolean" || (e.active && c.nodes.some((j) => !members[j])))
        throw new RangeError("Invalid active tetrahedron");
      c.active = e.active;
      c.rest.restore(stateArray(e.dm) as readonly number[]);
    }
    const config = new Configuration(deformableParameters, "object");
    config.restore(s.configuration);
    return new TetrahedralBody(
      particles,
      points.map((p) => [...p] as Vector3),
      members,
      cells,
      config,
      particles.stageName("volume/", typeof s.name === "string" ? s.name : undefined),
    );
  }
  dispose(): void {
    if (this.disposed) return;
    this.detach();
    for (const id of this.members) if (id && this.particles.has(id)) this.particles.destroy(id);
    this.disposed = true;
  }
}
