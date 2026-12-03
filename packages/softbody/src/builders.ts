import { ValidationError } from "@ningy/physics-core";
import type { ParticleSystem3 } from "@ningy/physics-particles";

/** Particles and constraint ranges of a built deformable. */
export interface Deformable {
  /** Particle indices in creation order. */
  readonly particles: readonly number[];
  readonly phase: number;
}

type Vec3 = readonly [number, number, number];

function positive(value: number, path: string): number {
  if (!(value > 0) || !Number.isFinite(value)) {
    throw new ValidationError(path, "expected a positive finite number");
  }
  return value;
}

function count(value: number, path: string, min: number): number {
  if (!Number.isInteger(value) || value < min) {
    throw new ValidationError(path, `expected an integer ≥ ${min}`);
  }
  return value;
}

export interface RopeDescriptor {
  readonly start: Vec3;
  readonly end: Vec3;
  /** Number of segments (particles = segments + 1). */
  readonly segments: number;
  readonly mass: number;
  /** Particle radius (collision thickness). */
  readonly radius: number;
  /** Stretch compliance (m/N); 0 is inextensible. */
  readonly compliance?: number;
  /** Compliance of the second-neighbour links that resist bending. Default: no bending resistance. */
  readonly bendCompliance?: number;
  /** Pin the first / last particle in place. */
  readonly pinStart?: boolean;
  readonly pinEnd?: boolean;
}

/**
 * A rope: a particle chain with distance constraints between neighbours
 * and, when `bendCompliance` is given, between second neighbours (bending).
 */
export function createRope(system: ParticleSystem3, d: RopeDescriptor): Deformable {
  const segments = count(d.segments, "segments", 1);
  const mass = positive(d.mass, "mass");
  const radius = positive(d.radius, "radius");
  const phase = system.allocatePhase();
  const particles: number[] = [];
  for (let i = 0; i <= segments; i++) {
    const t = i / segments;
    const isPinned = (i === 0 && d.pinStart === true) || (i === segments && d.pinEnd === true);
    particles.push(
      system.particles.add({
        position: [
          d.start[0] + t * (d.end[0] - d.start[0]),
          d.start[1] + t * (d.end[1] - d.start[1]),
          d.start[2] + t * (d.end[2] - d.start[2]),
        ],
        mass: isPinned ? Infinity : mass / (segments + 1),
        radius,
        phase,
      }),
    );
  }
  const columns = system.particles.columns;
  for (let i = 0; i < segments; i++) {
    system.distances.add(columns, particles[i]!, particles[i + 1]!, d.compliance ?? 0);
  }
  if (d.bendCompliance !== undefined) {
    for (let i = 0; i + 2 <= segments; i++) {
      system.distances.add(columns, particles[i]!, particles[i + 2]!, d.bendCompliance);
    }
  }
  return { particles, phase };
}

export interface ClothDescriptor {
  /** Corner of the cloth and the two edge vectors spanning it. */
  readonly origin: Vec3;
  readonly edgeU: Vec3;
  readonly edgeV: Vec3;
  /** Particles along each edge (≥ 2). */
  readonly resolutionU: number;
  readonly resolutionV: number;
  readonly mass: number;
  readonly radius: number;
  readonly stretchCompliance?: number;
  /** Shear links (cell diagonals). Default: same as stretch. */
  readonly shearCompliance?: number;
  /** Second-neighbour links resisting bending. Default: none. */
  readonly bendCompliance?: number;
  /** Grid coordinates [u, v] of pinned particles. */
  readonly pinned?: readonly (readonly [number, number])[];
}

/**
 * A rectangular cloth: a particle grid with stretch links (grid edges),
 * shear links (cell diagonals) and optional bend links (two cells apart).
 * Particle (u, v) has index `particles[v * resolutionU + u]`.
 */
export function createCloth(system: ParticleSystem3, d: ClothDescriptor): Deformable {
  const nu = count(d.resolutionU, "resolutionU", 2);
  const nv = count(d.resolutionV, "resolutionV", 2);
  const mass = positive(d.mass, "mass");
  const radius = positive(d.radius, "radius");
  const phase = system.allocatePhase();
  const pinned = new Set((d.pinned ?? []).map(([u, v]) => v * nu + u));
  const particles: number[] = [];
  for (let v = 0; v < nv; v++) {
    for (let u = 0; u < nu; u++) {
      const a = u / (nu - 1);
      const b = v / (nv - 1);
      particles.push(
        system.particles.add({
          position: [
            d.origin[0] + a * d.edgeU[0] + b * d.edgeV[0],
            d.origin[1] + a * d.edgeU[1] + b * d.edgeV[1],
            d.origin[2] + a * d.edgeU[2] + b * d.edgeV[2],
          ],
          mass: pinned.has(v * nu + u) ? Infinity : mass / (nu * nv),
          radius,
          phase,
        }),
      );
    }
  }
  const columns = system.particles.columns;
  const at = (u: number, v: number) => particles[v * nu + u]!;
  const stretch = d.stretchCompliance ?? 0;
  const shear = d.shearCompliance ?? stretch;
  for (let v = 0; v < nv; v++) {
    for (let u = 0; u < nu; u++) {
      if (u + 1 < nu) system.distances.add(columns, at(u, v), at(u + 1, v), stretch);
      if (v + 1 < nv) system.distances.add(columns, at(u, v), at(u, v + 1), stretch);
      if (u + 1 < nu && v + 1 < nv) {
        system.distances.add(columns, at(u, v), at(u + 1, v + 1), shear);
        system.distances.add(columns, at(u + 1, v), at(u, v + 1), shear);
      }
      if (d.bendCompliance !== undefined) {
        if (u + 2 < nu) system.distances.add(columns, at(u, v), at(u + 2, v), d.bendCompliance);
        if (v + 2 < nv) system.distances.add(columns, at(u, v), at(u, v + 2), d.bendCompliance);
      }
    }
  }
  return { particles, phase };
}

export interface SoftBlockDescriptor {
  readonly center: Vec3;
  readonly halfExtents: Vec3;
  /** Cells along each axis (≥ 1); particles = (n + 1)³ for a cube. */
  readonly resolution: readonly [number, number, number];
  readonly mass: number;
  readonly radius: number;
  /** Compliance of the edge links (shape stiffness). */
  readonly edgeCompliance?: number;
  /** Compliance of the tetrahedron volumes; 0 is incompressible. */
  readonly volumeCompliance?: number;
}

/**
 * A soft block: a particle lattice whose cells are split into five
 * tetrahedra each (alternating orientation so neighbouring cells share
 * faces), with distance links on every tetrahedron edge and a volume
 * constraint per tetrahedron (Müller's XPBD soft body).
 */
export function createSoftBlock(system: ParticleSystem3, d: SoftBlockDescriptor): Deformable {
  const [rx, ry, rz] = [
    count(d.resolution[0], "resolution[0]", 1),
    count(d.resolution[1], "resolution[1]", 1),
    count(d.resolution[2], "resolution[2]", 1),
  ];
  const mass = positive(d.mass, "mass");
  const radius = positive(d.radius, "radius");
  for (const [i, h] of d.halfExtents.entries()) positive(h, `halfExtents[${i}]`);
  const phase = system.allocatePhase();
  const particles: number[] = [];
  const total = (rx + 1) * (ry + 1) * (rz + 1);
  const index = (i: number, j: number, k: number) => particles[(k * (ry + 1) + j) * (rx + 1) + i]!;
  for (let k = 0; k <= rz; k++) {
    for (let j = 0; j <= ry; j++) {
      for (let i = 0; i <= rx; i++) {
        particles.push(
          system.particles.add({
            position: [
              d.center[0] - d.halfExtents[0] + (2 * d.halfExtents[0] * i) / rx,
              d.center[1] - d.halfExtents[1] + (2 * d.halfExtents[1] * j) / ry,
              d.center[2] - d.halfExtents[2] + (2 * d.halfExtents[2] * k) / rz,
            ],
            mass: mass / total,
            radius,
            phase,
          }),
        );
      }
    }
  }
  const columns = system.particles.columns;
  const edges = new Set<string>();
  const link = (a: number, b: number) => {
    const key = a < b ? `${a},${b}` : `${b},${a}`;
    if (edges.has(key)) return;
    edges.add(key);
    system.distances.add(columns, a, b, d.edgeCompliance ?? 0);
  };
  for (let k = 0; k < rz; k++) {
    for (let j = 0; j < ry; j++) {
      for (let i = 0; i < rx; i++) {
        const c = [
          index(i, j, k),
          index(i + 1, j, k),
          index(i + 1, j + 1, k),
          index(i, j + 1, k),
          index(i, j, k + 1),
          index(i + 1, j, k + 1),
          index(i + 1, j + 1, k + 1),
          index(i, j + 1, k + 1),
        ] as const;
        // Five-tetrahedron split; mirrored in alternate cells for conforming
        // faces. Mirroring reverses the winding, so the mirrored tetrahedra
        // list their first two vertices swapped: every tetrahedron then has
        // a positive signed volume and the volumes sum to the block's.
        const tets =
          (i + j + k) % 2 === 0
            ? [
                [0, 1, 3, 4],
                [1, 2, 3, 6],
                [1, 4, 5, 6],
                [3, 4, 6, 7],
                [1, 3, 4, 6],
              ]
            : [
                [0, 1, 2, 5],
                [3, 0, 2, 7],
                [5, 0, 4, 7],
                [5, 2, 7, 6],
                [2, 0, 5, 7],
              ];
        for (const [a, b, cc, e] of tets) {
          const ids = [c[a!]!, c[b!]!, c[cc!]!, c[e!]!] as const;
          system.volumes.add(columns, ids[0], ids[1], ids[2], ids[3], d.volumeCompliance ?? 0);
          for (let p = 0; p < 4; p++) for (let q = p + 1; q < 4; q++) link(ids[p]!, ids[q]!);
        }
      }
    }
  }
  return { particles, phase };
}
