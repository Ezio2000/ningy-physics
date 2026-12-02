import type { ParticleSystem3D } from "@ningy/physics-particles";
import type { FluidNeighborhood } from "../fluid/neighborhood.js";
/** Evaluate ∇×v and optionally add confinement with zero net force per connected fluid component. */
export function fluidCurl(
  particles: ParticleSystem3D,
  g: FluidNeighborhood,
  strength: number,
): void {
  const p = particles.data.fields,
    s = g.scratch.fields,
    n = particles.size,
    kernel = g.kernel;
  for (let i = 0; i < n; i++) {
    s.wx[i] =
      s.wy[i] =
      s.wz[i] =
      s.ex[i] =
      s.ey[i] =
      s.ez[i] =
      s.sumX[i] =
      s.sumY[i] =
      s.sumZ[i] =
      s.mass[i] =
        0;
    s.parent[i] = i;
  }
  const root = (id: number) => {
    let r = id;
    while (s.parent[r] !== r) {
      s.parent[r] = s.parent[s.parent[r]!]!;
      r = s.parent[r]!;
    }
    return r;
  };
  g.forEachPair((a, b, x, y, z, r2) => {
    const k = kernel.gradientFactor(r2),
      vx = p.vx[b]! - p.vx[a]!,
      vy = p.vy[b]! - p.vy[a]!,
      vz = p.vz[b]! - p.vz[a]!,
      wx = (y * vz - z * vy) * k,
      wy = (z * vx - x * vz) * k,
      wz = (x * vy - y * vx) * k,
      va = p.mass[a]! / s.density[a]!,
      vb = p.mass[b]! / s.density[b]!;
    s.wx[a] = s.wx[a]! + vb * wx;
    s.wy[a] = s.wy[a]! + vb * wy;
    s.wz[a] = s.wz[a]! + vb * wz;
    s.wx[b] = s.wx[b]! + va * wx;
    s.wy[b] = s.wy[b]! + va * wy;
    s.wz[b] = s.wz[b]! + va * wz;
    if (strength) {
      const ia = root(a),
        ib = root(b);
      if (ia !== ib) s.parent[Math.max(ia, ib)] = Math.min(ia, ib);
    }
  });
  if (!strength) return;
  for (let i = 0; i < n; i++) s.curl[i] = Math.hypot(s.wx[i]!, s.wy[i]!, s.wz[i]!);
  g.forEachPair((a, b, x, y, z, r2) => {
    const k = kernel.gradientFactor(r2) * (s.curl[b]! - s.curl[a]!),
      u = (k * p.mass[b]!) / s.density[b]!,
      v = (k * p.mass[a]!) / s.density[a]!;
    s.ex[a] = s.ex[a]! + u * x;
    s.ey[a] = s.ey[a]! + u * y;
    s.ez[a] = s.ez[a]! + u * z;
    s.ex[b] = s.ex[b]! + v * x;
    s.ey[b] = s.ey[b]! + v * y;
    s.ez[b] = s.ez[b]! + v * z;
  });
  for (let i = 0; i < n; i++) {
    const x = s.ex[i]!,
      y = s.ey[i]!,
      z = s.ez[i]!,
      len = Math.hypot(x, y, z),
      scale = len ? (strength * kernel.h * p.mass[i]!) / len : 0;
    const fx = scale * (y * s.wz[i]! - z * s.wy[i]!),
      fy = scale * (z * s.wx[i]! - x * s.wz[i]!),
      fz = scale * (x * s.wy[i]! - y * s.wx[i]!),
      r = root(i);
    s.parent[i] = r;
    s.ex[i] = fx;
    s.ey[i] = fy;
    s.ez[i] = fz;
    s.mass[r] = s.mass[r]! + p.mass[i]!;
    s.sumX[r] = s.sumX[r]! + fx;
    s.sumY[r] = s.sumY[r]! + fy;
    s.sumZ[r] = s.sumZ[r]! + fz;
  }
  for (let i = 0; i < n; i++) {
    const r = s.parent[i]!,
      share = p.mass[i]! / s.mass[r]!;
    p.fx[i] = p.fx[i]! + s.ex[i]! - share * s.sumX[r]!;
    p.fy[i] = p.fy[i]! + s.ey[i]! - share * s.sumY[r]!;
    p.fz[i] = p.fz[i]! + s.ez[i]! - share * s.sumZ[r]!;
  }
}
