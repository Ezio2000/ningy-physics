import { withNumericGuides } from "@ningy/physics-config";
import { Configuration, numberParameter } from "@ningy/physics-config";
import {
  positive,
  integer,
  nonnegative,
  stateRecord,
  stateArray,
  copyStateValue,
  type StateValue,
} from "@ningy/physics-core";
import { checkVector, type Vector2 } from "@ningy/physics-math";
import { DistanceConstraints } from "@ningy/physics-constraints";
import { solveDistances } from "@ningy/physics-solver";
import {
  ParticleSystem2D,
  type PlanarStage,
  type PlanarParticleId,
} from "@ningy/physics-particles";
export const planarElasticParameters = withNumericGuides(
  {
    stretchCompliance: numberParameter(0, 0, 1e10, {
      description: "Edge stretch compliance",
      unit: "m/N",
    }),
    areaCompliance: numberParameter(0, 0, 1e10, {
      description: "Triangle area compliance",
      unit: "m³/N",
    }),
    iterations: numberParameter(12, 1, 1024, { description: "Projection passes" }, "integer"),
  },
  {
    stretchCompliance: [[0, 0.001], [0, 0.1], 0.00001],
    areaCompliance: [[0, 0.001], [0, 0.1], 0.00001],
  },
);
type Triangle = readonly [number, number, number];
export interface PlanarMeshOptions {
  readonly positions: readonly Vector2[];
  readonly triangles: readonly Triangle[];
  readonly fixed?: readonly number[];
  readonly mass?: number;
  readonly stretchCompliance?: number;
  readonly areaCompliance?: number;
  readonly iterations?: number;
}
interface Face {
  keys: Triangle;
  rest: number;
  lambda: number;
}
const area = (a: Vector2, b: Vector2, c: Vector2) =>
  0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]));
/** A planar elastic mesh combines edge extension with signed triangle area. Pinned vertices have zero inverse mass. */
export class SoftMesh2D implements PlanarStage {
  readonly kind = "planar-mesh";
  private readonly links = new DistanceConstraints<"planar-edge">();
  private faces: Face[] = [];
  private readonly areaRows = new Int32Array(3);
  private readonly areaGx = new Float64Array(3);
  private readonly areaGy = new Float64Array(3);
  readonly configuration = new Configuration(planarElasticParameters, "object");
  private previousStretch = 0;
  private constructor(
    readonly particles: ParticleSystem2D,
    readonly vertices: PlanarParticleId[],
    compliance: number,
    iterations: number,
    stretch = 0,
  ) {
    this.previousStretch = stretch;
    this.configuration.update({
      areaCompliance: compliance,
      iterations,
      stretchCompliance: stretch,
    });
  }
  static sheet(p: ParticleSystem2D, o: PlanarMeshOptions): SoftMesh2D {
    const n = o.positions.length;
    if (!n || !o.triangles.length) throw new RangeError("A sheet needs triangles");
    o.positions.forEach((v) => checkVector(v, 2, "mesh position"));
    const fixed = new Set((o.fixed ?? []).map((i) => integer(i, 0, n - 1, "fixed particle"))),
      mass = positive(o.mass ?? 1, "particle mass"),
      stretch = nonnegative(o.stretchCompliance ?? 0, "stretch compliance"),
      compliance = nonnegative(o.areaCompliance ?? 0, "area compliance"),
      iterations = integer(o.iterations ?? 8, 1, 1024, "iterations");
    const rest = o.triangles.map((face) => {
      if (face.length !== 3) throw new RangeError("Invalid triangle");
      for (const i of face) integer(i, 0, n - 1, "triangle vertex");
      const a = area(o.positions[face[0]]!, o.positions[face[1]]!, o.positions[face[2]]!);
      if (!Number.isFinite(a) || Math.abs(a) < 1e-14)
        throw new RangeError("Degenerate planar triangle");
      return a;
    });
    p.data.ensureAdditional(n);
    for (const v of o.positions) {
      p.data.assertRepresentable("x", v[0]);
      p.data.assertRepresentable("y", v[1]);
    }
    const verts = o.positions.map((pos, i) =>
        p.create({ position: pos, fixed: fixed.has(i), mass }),
      ),
      mesh = new SoftMesh2D(p, verts, compliance, iterations, stretch),
      used = new Set<string>();
    for (const [i, tri] of o.triangles.entries()) {
      const keys = tri.map((j) => verts[j]!.index) as unknown as Triangle;
      mesh.faces.push({ keys, rest: rest[i]!, lambda: 0 });
      for (let k = 0; k < 3; k++) {
        const a = tri[k]!,
          b = tri[(k + 1) % 3]!,
          key = Math.min(a, b) + "/" + Math.max(a, b);
        if (used.has(key)) continue;
        used.add(key);
        mesh.links.create(
          verts[a]!.index,
          verts[b]!.index,
          Math.hypot(
            o.positions[b]![0] - o.positions[a]![0],
            o.positions[b]![1] - o.positions[a]![1],
          ),
          { compliance: stretch },
        );
      }
    }
    p.addStage(mesh);
    return mesh;
  }
  static rope(
    p: ParticleSystem2D,
    o: {
      start: Vector2;
      end: Vector2;
      segments: number;
      mass?: number;
      compliance?: number;
      iterations?: number;
      fixedEnd?: boolean;
    },
  ): SoftMesh2D {
    const k = integer(o.segments, 1, 1000000, "rope segments"),
      mass = positive(o.mass ?? 1, "mass"),
      compliance = nonnegative(o.compliance ?? 0, "rope compliance"),
      iterations = integer(o.iterations ?? 12, 1, 1024, "iterations");
    checkVector(o.start, 2, "start");
    checkVector(o.end, 2, "end");
    const dx = o.end[0] - o.start[0],
      dy = o.end[1] - o.start[1],
      length = positive(Math.hypot(dx, dy) / k, "rope length");
    p.data.ensureAdditional(k + 1);
    p.data.assertRepresentable("x", o.start[0]);
    p.data.assertRepresentable("y", o.start[1]);
    p.data.assertRepresentable("x", o.end[0]);
    p.data.assertRepresentable("y", o.end[1]);
    const verts = Array.from({ length: k + 1 }, (_, i) =>
      p.create({
        position: [o.start[0] + (dx * i) / k, o.start[1] + (dy * i) / k],
        fixed: i === 0 || (!!o.fixedEnd && i === k),
        mass,
      }),
    );
    const mesh = new SoftMesh2D(p, verts, 0, iterations, compliance);
    for (let i = 0; i < k; i++)
      mesh.links.create(verts[i]!.index, verts[i + 1]!.index, length, { compliance });
    p.addStage(mesh);
    return mesh;
  }
  edges(visit: (a: number, b: number) => void): void {
    const f = this.links.data.fields;
    for (let i = 0; i < this.links.size; i++)
      visit(this.particles.index.rowOf(f.keyA[i]!), this.particles.index.rowOf(f.keyB[i]!));
  }
  project(h: number): void {
    const p = this.particles,
      f = p.data.fields;
    const settings = this.configuration.resolve();
    if (settings.stretchCompliance !== this.previousStretch) {
      this.links.data.fields.compliance.fill(settings.stretchCompliance, 0, this.links.size);
      this.previousStretch = settings.stretchCompliance;
    }
    solveDistances(this.links, p.index, f, h, settings.iterations);
    const alpha = settings.areaCompliance / (h * h);
    const idx = this.areaRows,
      gx = this.areaGx,
      gy = this.areaGy;
    for (const face of this.faces) face.lambda = 0;
    for (let k = 0; k < settings.iterations; k++)
      for (const face of this.faces) {
        const a = (idx[0] = p.index.rowOf(face.keys[0])),
          b = (idx[1] = p.index.rowOf(face.keys[1])),
          c = (idx[2] = p.index.rowOf(face.keys[2])),
          ax = f.x[a]!,
          ay = f.y[a]!,
          bx = f.x[b]!,
          by = f.y[b]!,
          cx = f.x[c]!,
          cy = f.y[c]!;
        gx[0] = 0.5 * (by - cy);
        gx[1] = 0.5 * (cy - ay);
        gx[2] = 0.5 * (ay - by);
        gy[0] = 0.5 * (cx - bx);
        gy[1] = 0.5 * (ax - cx);
        gy[2] = 0.5 * (bx - ax);
        let weight = 0;
        for (let j = 0; j < 3; j++) weight += f.invMass[idx[j]!]! * (gx[j]! ** 2 + gy[j]! ** 2);
        if (!weight) continue;
        const error = 0.5 * ((bx - ax) * (cy - ay) - (by - ay) * (cx - ax)) - face.rest,
          dl = -(error + alpha * face.lambda) / (weight + alpha);
        face.lambda += dl;
        for (let j = 0; j < 3; j++) {
          const i = idx[j]!,
            s = f.invMass[i]! * dl,
            x = s * gx[j]!,
            y = s * gy[j]!;
          f.x[i] = f.x[i]! + x;
          f.y[i] = f.y[i]! + y;
          f.vx[i] = f.vx[i]! + x / h;
          f.vy[i] = f.vy[i]! + y / h;
        }
      }
  }
  removed(id: PlanarParticleId): void {
    this.links.forget(id.index);
    this.faces = this.faces.filter((f) => !f.keys.includes(id.index));
    const i = this.vertices.indexOf(id);
    if (i >= 0) this.vertices.splice(i, 1);
  }
  capture(): StateValue {
    return copyStateValue({
      vertices: this.vertices.map((v) => [v.index, v.generation]),
      faces: this.faces.map((f) => [...f.keys, f.rest]),
      compliance: this.configuration.get("areaCompliance"),
      iterations: this.configuration.get("iterations"),
      configuration: this.configuration.snapshot(),
      links: this.links.captureState(),
    });
  }
  static fromSnapshot(p: ParticleSystem2D, data: StateValue): SoftMesh2D {
    const s = stateRecord(data),
      owned = new Set<number>(),
      vertices = stateArray(s.vertices).map((v) => {
        const [i, g] = stateArray(v),
          id = typeof i === "number" ? p.at(i) : undefined;
        if (!id || id.generation !== g || owned.has(id.index))
          throw new RangeError("Invalid planar mesh vertex");
        owned.add(id.index);
        return id;
      });
    const mesh = new SoftMesh2D(
      p,
      vertices,
      nonnegative(typeof s.compliance === "number" ? s.compliance : NaN, "compliance"),
      integer(typeof s.iterations === "number" ? s.iterations : NaN, 1, 1024, "iterations"),
    );
    const validate = (key: number) => {
      if (!owned.has(key)) throw new RangeError("Unknown shell vertex");
    };
    mesh.links.loadState(copyStateValue(s.links), validate);
    for (const f of stateArray(s.faces)) {
      const values = stateArray(f);
      if (
        values.length !== 4 ||
        values.some((v) => typeof v !== "number" || !Number.isFinite(v)) ||
        !values[3] ||
        new Set(values.slice(0, 3)).size !== 3
      )
        throw new RangeError("Invalid planar area constraint");
      const [a, b, c, d] = values as [number, number, number, number];
      [a, b, c].forEach(validate);
      mesh.faces.push({ keys: [a, b, c], rest: d, lambda: 0 });
    }
    if (s.configuration !== undefined) {
      mesh.configuration.restore(s.configuration);
      mesh.previousStretch = NaN;
    }
    p.addStage(mesh);
    return mesh;
  }
}
