import { describe, expect, it } from "vitest";
import { Vector2 } from "@ningy/physics-math";
import {
  Aabb2,
  MassProperties2,
  NO_HIT,
  capsule2MassProperties,
  circleMassProperties,
  closestPointOnSegment2,
  convexHull2,
  polygonMassProperties,
  rayCapsule2,
  rayCircle,
  rayPolygon,
  raySegment2,
  SegmentDistance2,
  segmentDistance2,
} from "@ningy/physics-geometry";

describe("convexHull2", () => {
  it("returns counter-clockwise corners and drops interior and collinear points", () => {
    const points = [
      new Vector2(0, 0),
      new Vector2(1, 0),
      new Vector2(2, 0),
      new Vector2(2, 2),
      new Vector2(1, 1),
      new Vector2(0, 2),
      new Vector2(0, 1),
    ];
    const hull = convexHull2(points);
    expect(hull.map((i) => [points[i]!.x, points[i]!.y])).toEqual([
      [0, 0],
      [2, 0],
      [2, 2],
      [0, 2],
    ]);
    expect(convexHull2([new Vector2(), new Vector2(1, 1), new Vector2(2, 2)]).length).toBeLessThan(
      3,
    );
  });
});

describe("2D mass properties", () => {
  const props = new MassProperties2();

  it("integrates rectangles to the analytic value about an offset centroid", () => {
    const vertices = [new Vector2(4, 1), new Vector2(6, 1), new Vector2(6, 2), new Vector2(4, 2)];
    polygonMassProperties(vertices, 3, props);
    expect(props.mass).toBeCloseTo(6, 12);
    expect(props.center.equals(new Vector2(5, 1.5), 1e-12)).toBe(true);
    expect(props.inertia).toBeCloseTo((6 * (4 + 1)) / 12, 10);
    expect(() => polygonMassProperties(vertices.slice().reverse(), 1, props)).toThrow(RangeError);
  });

  it("reduces a zero-length capsule to a disc", () => {
    capsule2MassProperties(0, 1, 2, props);
    const disc = circleMassProperties(1, 2, new MassProperties2());
    expect(props.mass).toBeCloseTo(disc.mass, 12);
    expect(props.inertia).toBeCloseTo(disc.inertia, 12);
  });

  it("matches a polygonal approximation of a capsule", () => {
    const h = 1.5;
    const r = 0.5;
    capsule2MassProperties(h, r, 1, props);
    const vertices: Vector2[] = [];
    const segments = 2000;
    for (let i = 0; i <= segments; i++) {
      const angle = -Math.PI + (Math.PI * i) / segments;
      vertices.push(new Vector2(r * Math.cos(angle), -h + r * Math.sin(angle)));
    }
    for (let i = 0; i <= segments; i++) {
      const angle = (Math.PI * i) / segments;
      vertices.push(new Vector2(r * Math.cos(angle), h + r * Math.sin(angle)));
    }
    const approx = polygonMassProperties(vertices.reverse().reverse(), 1, new MassProperties2());
    expect(approx.mass).toBeCloseTo(props.mass, 4);
    expect(approx.inertia).toBeCloseTo(props.inertia, 4);
  });
});

describe("2D queries", () => {
  it("bounds, projects and casts", () => {
    const box = new Aabb2().expandByPoint(new Vector2(0, 0)).expandByPoint(new Vector2(2, 1));
    expect(box.perimeter()).toBe(6);
    expect(box.overlaps(new Aabb2().set(new Vector2(2, 1), new Vector2(3, 3)))).toBe(true);
    const out = new Vector2();
    expect(closestPointOnSegment2(new Vector2(5, 5), new Vector2(), new Vector2(1, 0), out)).toBe(
      1,
    );
    const normal = new Vector2();
    expect(rayCircle(new Vector2(-3, 0), new Vector2(1, 0), new Vector2(), 1, 10, normal)).toBe(2);
    expect(normal.equals(new Vector2(-1, 0), 1e-12)).toBe(true);
    expect(
      raySegment2(
        new Vector2(0, -2),
        new Vector2(0, 1),
        new Vector2(-1, 0),
        new Vector2(1, 0),
        10,
        normal,
      ),
    ).toBe(2);
    expect(normal.equals(new Vector2(0, -1), 1e-12)).toBe(true);
    expect(
      raySegment2(new Vector2(0, -2), new Vector2(1, 0), new Vector2(-1, 0), new Vector2(1, 0), 10),
    ).toBe(NO_HIT);
  });
});

describe("2D segment distance and ray casts", () => {
  it("classifies vertex and edge configurations through fractions", () => {
    const out = new SegmentDistance2();
    segmentDistance2(
      new Vector2(0, 0),
      new Vector2(1, 0),
      new Vector2(2, 1),
      new Vector2(3, 2),
      out,
    );
    expect([out.fraction1, out.fraction2]).toEqual([1, 0]);
    expect(out.distanceSquared).toBeCloseTo(2, 12);
    segmentDistance2(
      new Vector2(0, 0),
      new Vector2(2, 0),
      new Vector2(1, 1),
      new Vector2(1, 3),
      out,
    );
    expect(out.fraction1).toBeCloseTo(0.5, 12);
    expect(out.distanceSquared).toBeCloseTo(1, 12);
  });

  it("casts rays against polygons and capsules", () => {
    const vertices = [-1, -1, 1, -1, 1, 1, -1, 1];
    const normals = [0, -1, 1, 0, 0, 1, -1, 0];
    const normal = new Vector2();
    expect(
      rayPolygon(new Vector2(-5, 0), new Vector2(1, 0), vertices, normals, 4, 100, normal),
    ).toBe(4);
    expect(normal.equals(new Vector2(-1, 0))).toBe(true);
    expect(rayPolygon(new Vector2(-5, 3), new Vector2(1, 0), vertices, normals, 4, 100)).toBe(
      NO_HIT,
    );
    expect(rayPolygon(new Vector2(0, 0), new Vector2(1, 0), vertices, normals, 4, 100)).toBe(0);
    const a = new Vector2(0, -1);
    const b = new Vector2(0, 1);
    expect(rayCapsule2(new Vector2(-5, 0), new Vector2(1, 0), a, b, 0.5, 100, normal)).toBeCloseTo(
      4.5,
      12,
    );
    expect(normal.equals(new Vector2(-1, 0), 1e-12)).toBe(true);
    expect(rayCapsule2(new Vector2(0, -5), new Vector2(0, 1), a, b, 0.5, 100, normal)).toBeCloseTo(
      3.5,
      12,
    );
    expect(normal.equals(new Vector2(0, -1), 1e-12)).toBe(true);
  });
});
