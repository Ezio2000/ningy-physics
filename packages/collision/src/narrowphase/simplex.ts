import { vertex, type MinkowskiVertex } from "./support.js";
/** Johnson subdistance by affine projection on all nonempty faces of a simplex (at most 15).
 * Every accepted barycentric vector is feasible. Singular subfaces reduce to lower dimensions.
 */
export class Simplex {
  readonly points = [vertex(), vertex(), vertex(), vertex()];
  readonly weights = new Float64Array(4);
  private readonly candidate = new Float64Array(4);
  private readonly bestWeights = new Float64Array(4);
  private readonly indices = new Int32Array(4);
  size = 0;
  x = 0;
  y = 0;
  z = 0;
  reduce(): void {
    let best = Infinity;
    const ws = this.candidate,
      ids = this.indices,
      p = this.points,
      old = this.size;
    for (let mask = 1; mask < 1 << old; mask++) {
      let n = 0;
      for (let i = 0; i < old; i++) if (mask & (1 << i)) ids[n++] = i;
      ws.fill(0);
      const k = ids[0]!,
        a = p[k]!;
      ws[k] = 1;
      if (n >= 2) {
        const h = ids[1]!,
          b = p[h]!,
          ux = b.x - a.x,
          uy = b.y - a.y,
          uz = b.z - a.z,
          uu = ux * ux + uy * uy + uz * uz;
        if (!uu) continue;
        if (n === 2) {
          const t = -(a.x * ux + a.y * uy + a.z * uz) / uu;
          ws[h] = t;
          ws[k] = 1 - t;
        } else {
          const j = ids[2]!,
            c = p[j]!,
            vx = c.x - a.x,
            vy = c.y - a.y,
            vz = c.z - a.z,
            nx = uy * vz - uz * vy,
            ny = uz * vx - ux * vz,
            nz = ux * vy - uy * vx,
            nn = nx * nx + ny * ny + nz * nz;
          if (nn <= 1e-28 * uu * (vx * vx + vy * vy + vz * vz)) continue;
          if (n === 3) {
            const t =
              -(
                (a.y * vz - a.z * vy) * nx +
                (a.z * vx - a.x * vz) * ny +
                (a.x * vy - a.y * vx) * nz
              ) / nn;
            const s =
              -(
                (uy * a.z - uz * a.y) * nx +
                (uz * a.x - ux * a.z) * ny +
                (ux * a.y - uy * a.x) * nz
              ) / nn;
            ws[h] = t;
            ws[j] = s;
            ws[k] = 1 - t - s;
          } else {
            const l = ids[3]!,
              d = p[l]!,
              wx = d.x - a.x,
              wy = d.y - a.y,
              wz = d.z - a.z,
              det = nx * wx + ny * wy + nz * wz;
            if (det * det <= 1e-28 * nn * (wx * wx + wy * wy + wz * wz)) continue;
            const t =
              -(a.x * (vy * wz - vz * wy) + a.y * (vz * wx - vx * wz) + a.z * (vx * wy - vy * wx)) /
              det;
            const s =
              -(a.x * (wy * uz - wz * uy) + a.y * (wz * ux - wx * uz) + a.z * (wx * uy - wy * ux)) /
              det;
            const r = -(a.x * nx + a.y * ny + a.z * nz) / det;
            ws[h] = t;
            ws[j] = s;
            ws[l] = r;
            ws[k] = 1 - t - s - r;
          }
        }
      }
      let valid = true,
        total = 0;
      for (let i = 0; i < n; i++) {
        const j = ids[i]!,
          v = ws[j]!;
        if (v < -1e-14) {
          valid = false;
          break;
        }
        ws[j] = Math.max(0, v);
        total += ws[j]!;
      }
      if (!valid) continue;
      let x = 0,
        y = 0,
        z = 0;
      for (let i = 0; i < n; i++) {
        const j = ids[i]!,
          t = ws[j]! / total,
          v = p[j]!;
        ws[j] = t;
        x += t * v.x;
        y += t * v.y;
        z += t * v.z;
      }
      const d = x * x + y * y + z * z;
      if (d >= best) continue;
      best = d;
      this.x = x;
      this.y = y;
      this.z = z;
      this.bestWeights.set(ws);
    }
    let count = 0;
    for (let i = 0; i < old; i++)
      if (this.bestWeights[i]! > 0) {
        const a = p[count]!;
        p[count] = p[i]!;
        p[i] = a;
        this.weights[count++] = this.bestWeights[i]!;
      }
    this.size = count;
  }
  duplicate(v: MinkowskiVertex, epsilon: number): boolean {
    for (let i = 0; i < this.size; i++) {
      const p = this.points[i]!,
        x = p.x - v.x,
        y = p.y - v.y,
        z = p.z - v.z;
      if (x * x + y * y + z * z <= epsilon * epsilon) return true;
    }
    return false;
  }
}
