import { PolarRotation } from "@ningy/physics-math";
import type { DeformableSettings } from "../material/deformable.js";
import { TetraElasticity, type TetRest } from "../fem/tetrahedron.js";
export class TetraProjection {
  private readonly kernel = new TetraElasticity();
  private readonly polar = new PolarRotation();
  private readonly covariance = new Float64Array(9);
  private readonly rotation = new Float64Array(9);
  private readonly reference = new Float64Array(12);
  private readonly currentCenter = new Float64Array(3);
  private readonly restCenter = new Float64Array(3);
  project(
    rest: TetRest,
    x: Float64Array,
    inv: Float64Array,
    lambda: Float64Array,
    dt: number,
    s: DeformableSettings,
    stiffness: number,
  ): void {
    const k = this.kernel,
      xpbd = s.method === "xpbd";
    // Three column stretches, three column dot products (shear), and relative signed volume.
    for (let row = 0; row < 7; row++) {
      k.kinematics(rest, x);
      const g = k.derivative,
        f = k.f;
      g.fill(0);
      let error: number, compliance: number;
      if (row === 6) {
        error = k.jacobian - 1;
        g.set(k.cofactor);
        compliance = s.volumeCompliance;
      } else if (row < 3) {
        const len = Math.hypot(f[row]!, f[3 + row]!, f[6 + row]!);
        if (len < 1e-14) continue;
        error = len - 1;
        for (let i = 0; i < 3; i++) g[3 * i + row] = f[3 * i + row]! / len;
        compliance = s.stretchCompliance;
      } else {
        const a = row === 3 ? 0 : row === 4 ? 0 : 1,
          b = row === 3 ? 1 : 2;
        error = 0;
        for (let i = 0; i < 3; i++) {
          const u = f[3 * i + a]!,
            v = f[3 * i + b]!;
          error += u * v;
          g[3 * i + a] = v;
          g[3 * i + b] = u;
        }
        compliance = s.shearCompliance;
      }
      k.nodalGradients(g, rest.inverse);
      const grads = k.gradients,
        alpha = xpbd ? compliance / (rest.volume * dt * dt) : 0;
      let weight = 0;
      for (let n = 0; n < 4; n++) {
        const p = 3 * n;
        weight += inv[n]! * (grads[p]! ** 2 + grads[p + 1]! ** 2 + grads[p + 2]! ** 2);
      }
      if (!weight) continue;
      const dl = ((-error - alpha * lambda[row]!) / (weight + alpha)) * (xpbd ? 1 : stiffness);
      lambda[row] = lambda[row]! + dl;
      for (let i = 0; i < 12; i++) x[i] = x[i]! + inv[Math.floor(i / 3)]! * grads[i]! * dl;
    }
  }
  match(
    rest: TetRest,
    x: Float64Array,
    mass: Float64Array,
    inv: Float64Array,
    stiffness: number,
  ): void {
    const ref = this.reference,
      A = this.covariance,
      r = this.rotation,
      p = this.currentCenter,
      q = this.restCenter;
    p.fill(0);
    q.fill(0);
    A.fill(0);
    let total = 0;
    for (let i = 1; i < 4; i++)
      for (let j = 0; j < 3; j++) ref[3 * i + j] = rest.dm[3 * j + i - 1]!;
    for (let i = 0; i < 4; i++) {
      total += mass[i]!;
      for (let j = 0; j < 3; j++) {
        p[j] = p[j]! + mass[i]! * (x[3 * i + j]! - x[j]!);
        q[j] = q[j]! + mass[i]! * ref[3 * i + j]!;
      }
    }
    for (let j = 0; j < 3; j++) {
      p[j] = x[j]! + p[j]! / total;
      q[j] = q[j]! / total;
    }
    for (let i = 0; i < 4; i++)
      for (let a = 0; a < 3; a++)
        for (let b = 0; b < 3; b++)
          A[3 * a + b] =
            A[3 * a + b]! + mass[i]! * (x[3 * i + a]! - p[a]!) * (ref[3 * i + b]! - q[b]!);
    this.polar.extract(A, r);
    for (let i = 0; i < 4; i++)
      if (inv[i])
        for (let a = 0; a < 3; a++) {
          let goal = p[a]!;
          for (let b = 0; b < 3; b++) goal += r[a * 3 + b]! * (ref[3 * i + b]! - q[b]!);
          x[3 * i + a] = x[3 * i + a]! + stiffness * (goal - x[3 * i + a]!);
        }
  }
}
