import { nonnegative } from "@ningy/physics-core";
import { Float64Columns } from "@ningy/physics-memory";
import { SpatialHash3D } from "../neighborhood/spatial-hash.js";
import type { ParticleSystem3D } from "../system/particle-system.js";

/** Two-way vertex-sampled boundary between two particle groups, including fluid and deformable groups. */
export class ParticleGroupContacts {
  private readonly points = new Float64Columns(["x", "y", "z"]);
  private readonly grid = new SpatialHash3D();
  private readonly friction: number;
  private readonly restitution: number;
  constructor(
    private readonly first: ParticleSystem3D,
    private readonly second: ParticleSystem3D,
    options: { friction?: number; restitution?: number } = {},
  ) {
    if (first === second) throw new Error("Expected two distinct particle groups");
    this.friction = nonnegative(options.friction ?? 0.3, "friction");
    this.restitution = nonnegative(options.restitution ?? 0, "restitution");
    if (this.restitution > 1) throw new RangeError("Restitution must be at most one");
  }
  solve(): number {
    const split = this.first.size,
      total = split + this.second.size;
    if (!split || total === split) return 0;
    while (this.points.size < total) this.points.append();
    const coordinates = this.points.fields;
    let radius = 0,
      offset = 0;
    for (const group of [this.first, this.second]) {
      const f = group.data.fields;
      for (let i = 0; i < group.size; i++) {
        coordinates.x[offset + i] = f.x[i]!;
        coordinates.y[offset + i] = f.y[i]!;
        coordinates.z[offset + i] = f.z[i]!;
        radius = Math.max(radius, f.radius[i]!);
      }
      offset += group.size;
    }
    this.grid.rebuild(coordinates, total, 2 * radius);
    const a = this.first.data.fields,
      b = this.second.data.fields;
    let contacts = 0;
    this.grid.forEachPair((i, combined) => {
      if (i >= split || combined < split) return;
      const j = combined - split,
        wa = a.invMass[i]!,
        wb = b.invMass[j]!,
        mass = wa + wb;
      if (mass === 0) return;
      const dx = b.x[j]! - a.x[i]!,
        dy = b.y[j]! - a.y[i]!,
        dz = b.z[j]! - a.z[i]!,
        d = Math.hypot(dx, dy, dz),
        depth = a.radius[i]! + b.radius[j]! - d;
      if (depth < 0) return;
      contacts++;
      const nx = d ? dx / d : 1,
        ny = d ? dy / d : 0,
        nz = d ? dz / d : 0,
        da = (wa * depth) / mass,
        db = (wb * depth) / mass;
      a.x[i] = a.x[i]! - da * nx;
      a.y[i] = a.y[i]! - da * ny;
      a.z[i] = a.z[i]! - da * nz;
      b.x[j] = b.x[j]! + db * nx;
      b.y[j] = b.y[j]! + db * ny;
      b.z[j] = b.z[j]! + db * nz;
      const vx = b.vx[j]! - a.vx[i]!,
        vy = b.vy[j]! - a.vy[i]!,
        vz = b.vz[j]! - a.vz[i]!,
        vn = vx * nx + vy * ny + vz * nz;
      if (vn >= 0) return;
      const normal = (-(1 + this.restitution) * vn) / mass,
        tx = vx - vn * nx,
        ty = vy - vn * ny,
        tz = vz - vn * nz,
        slip = Math.hypot(tx, ty, tz);
      const tangent = slip ? Math.min(1 / mass, (this.friction * normal) / slip) : 0;
      const jx = normal * nx - tangent * tx,
        jy = normal * ny - tangent * ty,
        jz = normal * nz - tangent * tz;
      a.vx[i] = a.vx[i]! - wa * jx;
      a.vy[i] = a.vy[i]! - wa * jy;
      a.vz[i] = a.vz[i]! - wa * jz;
      b.vx[j] = b.vx[j]! + wb * jx;
      b.vy[j] = b.vy[j]! + wb * jy;
      b.vz[j] = b.vz[j]! + wb * jz;
    });
    return contacts;
  }
}
