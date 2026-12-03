import { it, expect } from "vitest";
import {
  MassProperties2D,
  polyhedralMass,
  MassProperties3D,
  parallelAxis3D,
} from "@ningy/physics-dynamics";
import { axisAngle, type Transform3D } from "@ningy/physics-math";
const frame = (x: number, y = 0, angle = 0): Transform3D => ({
  position: [x, y, 0],
  orientation: axisAngle([0, 0, 1], angle),
});
it("reconstructs the inertia of a solid from offset rotated parts at large world coordinates", () => {
  const a = MassProperties3D.box([0.5, 1, 2], 3);
  for (const base of [0, 1e12]) {
    const c = MassProperties3D.combine([
      { properties: a, transform: frame(base, 0.5, Math.PI / 2) },
      { properties: a, transform: frame(base, -0.5, Math.PI / 2) },
    ]);
    expect(c.center).toEqual([base, 0, 0]);
    expect(c.mass).toBe(6);
    expect(c.inertia).toEqual(
      MassProperties3D.box([1, 1, 2], 6).inertia.map((x) => expect.closeTo(x, 12)),
    );
  }
  const shift = parallelAxis3D([1, 1, 1, 0, 0, 0], 2, [1, 2, 3]);
  expect(shift).toEqual([27, 21, 11, -4, -6, -12]);
});
it("matches direct radial and axial disk integration for cones and capsules", () => {
  const count = 10000,
    r = 0.7,
    h = 1.3;
  for (const kind of ["capsule", "cone", "cylinder"] as const) {
    const p = MassProperties3D[kind](r, h, 2.3),
      lo = kind === "capsule" ? -h - r : -h / 2,
      hi = -lo;
    let m = 0,
      y = 0,
      ix = 0,
      iy = 0;
    for (let i = 0; i < count; i++) {
      const t = lo + ((i + 0.5) * (hi - lo)) / count,
        radius =
          kind === "cone"
            ? (r * (hi - t)) / (hi - lo)
            : kind === "capsule"
              ? Math.sqrt(r * r - Math.max(0, Math.abs(t) - h) ** 2)
              : r;
      const dm = radius ** 2;
      m += dm;
      y += dm * t;
      ix += dm * (radius ** 2 / 4 + (t - p.center[1]) ** 2);
      iy += (dm * radius ** 2) / 2;
    }
    expect(y / m).toBeCloseTo(p.center[1], 7);
    expect((ix / m) * p.mass).toBeCloseTo(p.inertia[0], 6);
    expect((iy / m) * p.mass).toBeCloseTo(p.inertia[1], 6);
  }
  expect(MassProperties3D.capsule(2, 0, 4)).toEqual(MassProperties3D.sphere(2, 4));
});

it("integrates concave planar boundaries and signed tetrahedral moments in either winding", () => {
  const polygon = [
    [0, 0],
    [2, 0],
    [2, 1],
    [1, 1],
    [1, 2],
    [0, 2],
  ] as const;
  for (const v of [polygon, [...polygon].reverse()]) {
    const p = MassProperties2D.polygon(v, 2);
    expect(p.mass).toBe(6);
    expect(p.center).toEqual([expect.closeTo(5 / 6, 14), expect.closeTo(5 / 6, 14)]);
    expect(p.inertia).toBeCloseTo(11 / 3, 13);
  }
  const vertices = [
      [9, 0, 0],
      [10, 0, 0],
      [9, 1, 0],
      [9, 0, 1],
    ] as const,
    indices = [0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3];
  for (const faces of [indices, [...indices].reverse()]) {
    const data = polyhedralMass(vertices, faces, 6);
    expect(data.mass).toBe(1);
    expect(data.center).toEqual([9.25, 0.25, 0.25]);
    expect(data.inertia).toEqual(
      [3 / 40, 3 / 40, 3 / 40, 1 / 80, 1 / 80, 1 / 80].map((v) => expect.closeTo(v, 14)),
    );
  }
  expect(() => polyhedralMass(vertices, [...indices.slice(0, 9), 0, 3, 2], 1)).toThrow();
});
