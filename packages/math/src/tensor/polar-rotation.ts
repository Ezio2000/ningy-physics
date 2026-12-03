/** Least-squares proper rotation minimizing ||F−R||². The maximizer of the quaternion quadratic
 * tr(RᵀF) is the largest eigenvector of a real symmetric 4×4 matrix. Works at rank loss and inversion.
 */
export class PolarRotation {
  private readonly a = new Float64Array(16);
  private readonly vectors = new Float64Array(16);
  extract(f: ArrayLike<number>, out: Float64Array): Float64Array {
    if (f.length !== 9 || out.length < 9) throw new RangeError("Expected a 3 by 3 matrix");
    let scale = 0;
    for (let i = 0; i < 9; i++) scale = Math.max(scale, Math.abs(f[i]!));
    if (!Number.isFinite(scale)) throw new RangeError("Invalid deformation gradient");
    const a = this.a,
      v = this.vectors;
    v.fill(0);
    for (let i = 0; i < 4; i++) v[5 * i] = 1;
    if (scale === 0) {
      out.fill(0, 0, 9);
      out[0] = out[4] = out[8] = 1;
      return out;
    }
    const x = f[0]! / scale,
      y = f[4]! / scale,
      z = f[8]! / scale;
    a[0] = x + y + z;
    a[5] = x - y - z;
    a[10] = y - x - z;
    a[15] = z - x - y;
    a[1] = a[4] = f[7]! / scale - f[5]! / scale;
    a[2] = a[8] = f[2]! / scale - f[6]! / scale;
    a[3] = a[12] = f[3]! / scale - f[1]! / scale;
    a[6] = a[9] = f[1]! / scale + f[3]! / scale;
    a[7] = a[13] = f[2]! / scale + f[6]! / scale;
    a[11] = a[14] = f[5]! / scale + f[7]! / scale;
    for (let pass = 0; pass < 32; pass++) {
      let changed = false;
      for (let p = 0; p < 3; p++)
        for (let q = p + 1; q < 4; q++) {
          const off = a[4 * p + q]!,
            pp = a[5 * p]!,
            qq = a[5 * q]!;
          if (Math.abs(off) <= 4 * Number.EPSILON) continue;
          const tau = (qq - pp) / (2 * off),
            t = (tau >= 0 ? 1 : -1) / (Math.abs(tau) + Math.hypot(1, tau)),
            c = 1 / Math.hypot(1, t),
            s = c * t;
          a[5 * p] = pp - t * off;
          a[5 * q] = qq + t * off;
          a[4 * p + q] = a[4 * q + p] = 0;
          for (let k = 0; k < 4; k++) {
            if (k !== p && k !== q) {
              const u = a[4 * k + p]!,
                w = a[4 * k + q]!;
              a[4 * p + k] = a[4 * k + p] = c * u - s * w;
              a[4 * q + k] = a[4 * k + q] = s * u + c * w;
            }
            const u = v[4 * k + p]!,
              w = v[4 * k + q]!;
            v[4 * k + p] = c * u - s * w;
            v[4 * k + q] = s * u + c * w;
          }
          changed = true;
        }
      if (!changed) break;
    }
    let j = 0;
    for (let i = 1; i < 4; i++) if (a[5 * i]! > a[5 * j]!) j = i;
    const w = v[j]!,
      i = v[4 + j]!,
      b = v[8 + j]!,
      c = v[12 + j]!;
    out[0] = 1 - 2 * (b * b + c * c);
    out[1] = 2 * (i * b - w * c);
    out[2] = 2 * (i * c + w * b);
    out[3] = 2 * (i * b + w * c);
    out[4] = 1 - 2 * (i * i + c * c);
    out[5] = 2 * (b * c - w * i);
    out[6] = 2 * (i * c - w * b);
    out[7] = 2 * (b * c + w * i);
    out[8] = 1 - 2 * (i * i + b * b);
    return out;
  }
}
