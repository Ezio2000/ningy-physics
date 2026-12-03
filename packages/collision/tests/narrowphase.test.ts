import { describe, expect, it } from "vitest";
import { Quaternion, Vector3 } from "@ningy/physics-math";
import {
  BoxShape,
  CapsuleShape,
  ManifoldBuilder3,
  Pose3,
  type Shape3,
  SphereShape,
  createDefaultDispatcher3,
} from "@ningy/physics-collision";

const settings = { speculativeDistance: 0.02, edgeAxisTolerance: 0.005 };
const dispatcher = createDefaultDispatcher3();

function pose(position: Vector3, rotation = new Quaternion()): Pose3 {
  const p = new Pose3();
  p.position.copy(position);
  p.rotation.copy(rotation);
  p.matrix.setFromQuaternion(rotation);
  return p;
}

function collide(a: Shape3, poseA: Pose3, b: Shape3, poseB: Pose3): ManifoldBuilder3 {
  const out = new ManifoldBuilder3();
  dispatcher.generate(a, poseA, b, poseB, settings, out);
  return out;
}

function point(out: ManifoldBuilder3, which: "A" | "B", k: number): Vector3 {
  const data = which === "A" ? out.pointA : out.pointB;
  return new Vector3().fromArray(data, 3 * k);
}

/** Every point must satisfy separation = (pB − pA)·n. */
function expectConsistent(out: ManifoldBuilder3): void {
  expect(out.normal.length()).toBeCloseTo(1, 9);
  for (let k = 0; k < out.count; k++) {
    const d = point(out, "B", k)
      .sub(point(out, "A", k))
      .dot(out.normal);
    expect(d).toBeCloseTo(out.separation[k]!, 9);
  }
}

const yAxis = new Vector3(0, 1, 0);

describe("sphere contacts", () => {
  it("reports penetration, speculative gaps and misses for sphere pairs", () => {
    const s = new SphereShape(1);
    const overlap = collide(s, pose(new Vector3()), s, pose(new Vector3(1.5, 0, 0)));
    expect(overlap.count).toBe(1);
    expect(overlap.separation[0]).toBeCloseTo(-0.5, 12);
    expect(overlap.normal.equals(new Vector3(1, 0, 0))).toBe(true);
    expectConsistent(overlap);
    expect(collide(s, pose(new Vector3()), s, pose(new Vector3(2.01, 0, 0))).count).toBe(1);
    expect(collide(s, pose(new Vector3()), s, pose(new Vector3(2.05, 0, 0))).count).toBe(0);
  });

  it("handles boxes from outside faces, corners and from inside", () => {
    const sphere = new SphereShape(0.5);
    const box = new BoxShape(new Vector3(1, 1, 1));
    const above = collide(sphere, pose(new Vector3(0, 1.4, 0)), box, pose(new Vector3()));
    expect(above.normal.equals(new Vector3(0, -1, 0), 1e-12)).toBe(true);
    expect(above.separation[0]).toBeCloseTo(-0.1, 12);
    expectConsistent(above);
    const corner = collide(sphere, pose(new Vector3(1.2, 1.2, 1.2)), box, pose(new Vector3()));
    expect(corner.separation[0]).toBeCloseTo(Math.sqrt(3 * 0.04) - 0.5, 12);
    expectConsistent(corner);
    const inside = collide(sphere, pose(new Vector3(0, 0.8, 0)), box, pose(new Vector3()));
    expect(inside.normal.equals(new Vector3(0, -1, 0), 1e-12)).toBe(true);
    expect(inside.separation[0]).toBeCloseTo(-0.2 - 0.5, 12);
    expectConsistent(inside);
  });

  it("treats spheres against capsules as spheres on the core segment", () => {
    const out = collide(
      new SphereShape(0.5),
      pose(new Vector3(0.9, 0.5, 0)),
      new CapsuleShape(1, 0.5),
      pose(new Vector3()),
    );
    expect(out.separation[0]).toBeCloseTo(-0.1, 12);
    expect(out.normal.equals(new Vector3(-1, 0, 0), 1e-12)).toBe(true);
  });

  it("flips the manifold for swapped shape order", () => {
    const sphere = new SphereShape(0.5);
    const box = new BoxShape(new Vector3(1, 1, 1));
    const ab = collide(sphere, pose(new Vector3(0, 1.4, 0)), box, pose(new Vector3()));
    const ba = collide(box, pose(new Vector3()), sphere, pose(new Vector3(0, 1.4, 0)));
    expect(ba.normal.equals(ab.normal.clone().negate())).toBe(true);
    expect(point(ba, "A", 0).equals(point(ab, "B", 0))).toBe(true);
    expectConsistent(ba);
  });
});

describe("capsule contacts", () => {
  const capsule = new CapsuleShape(1, 0.25);
  const lying = new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), Math.PI / 2);

  it("produces a single point for crossing capsules and two for parallel ones", () => {
    const crossing = collide(
      capsule,
      pose(new Vector3(0, 0, 0), lying),
      capsule,
      pose(
        new Vector3(0, 0.45, 0),
        new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), Math.PI / 2),
      ),
    );
    expect(crossing.count).toBe(1);
    expect(crossing.separation[0]).toBeCloseTo(-0.05, 12);
    const parallel = collide(
      capsule,
      pose(new Vector3(), lying),
      capsule,
      pose(new Vector3(0.5, 0.45, 0), lying),
    );
    expect(parallel.count).toBe(2);
    expect(parallel.normal.equals(yAxis, 1e-12)).toBe(true);
    for (let k = 0; k < 2; k++) expect(parallel.separation[k]).toBeCloseTo(-0.05, 12);
    expectConsistent(parallel);
  });

  it("rests on box faces with two points and resolves deep penetration", () => {
    const box = new BoxShape(new Vector3(2, 0.5, 2));
    const resting = collide(
      capsule,
      pose(new Vector3(0.3, 0.74, 0), lying),
      box,
      pose(new Vector3()),
    );
    expect(resting.count).toBe(2);
    expect(resting.normal.equals(new Vector3(0, -1, 0), 1e-12)).toBe(true);
    for (let k = 0; k < 2; k++) expect(resting.separation[k]).toBeCloseTo(-0.01, 12);
    expectConsistent(resting);
    const upright = collide(capsule, pose(new Vector3(0, 1.7, 0)), box, pose(new Vector3()));
    expect(upright.count).toBe(1);
    expect(upright.separation[0]).toBeCloseTo(-0.05, 12);
    const deep = collide(capsule, pose(new Vector3(0, 0.3, 0), lying), box, pose(new Vector3()));
    expect(deep.count).toBeGreaterThan(0);
    expect(deep.normal.equals(new Vector3(0, -1, 0), 1e-9)).toBe(true);
    for (let k = 0; k < deep.count; k++) expect(deep.separation[k]).toBeCloseTo(-0.45, 9);
    expectConsistent(deep);
  });
});

describe("box contacts", () => {
  const ground = new BoxShape(new Vector3(5, 0.5, 5));
  const cube = new BoxShape(new Vector3(0.5, 0.5, 0.5));

  it("returns a four-point face manifold for a resting cube", () => {
    const out = collide(ground, pose(new Vector3()), cube, pose(new Vector3(0.2, 0.99, -0.3)));
    expect(out.count).toBe(4);
    expect(out.normal.equals(yAxis, 1e-12)).toBe(true);
    for (let k = 0; k < 4; k++) expect(out.separation[k]).toBeCloseTo(-0.01, 12);
    expectConsistent(out);
    const ids = new Set(Array.from(out.id.subarray(0, 4)));
    expect(ids.size).toBe(4);
  });

  it("keeps feature ids while the cube slides", () => {
    const first = collide(ground, pose(new Vector3()), cube, pose(new Vector3(0, 0.99, 0)));
    const second = collide(ground, pose(new Vector3()), cube, pose(new Vector3(0.05, 0.995, 0.02)));
    expect(Array.from(second.id.subarray(0, 4)).sort()).toEqual(
      Array.from(first.id.subarray(0, 4)).sort(),
    );
  });

  it("reduces clipped polygons of rotated faces to four points spanning the overlap", () => {
    const rotated = new Quaternion().setFromAxisAngle(yAxis, Math.PI / 4);
    const out = collide(cube, pose(new Vector3()), cube, pose(new Vector3(0, 0.99, 0), rotated));
    expect(out.count).toBe(4);
    expectConsistent(out);
    for (let k = 0; k < 4; k++) expect(out.separation[k]).toBeCloseTo(-0.01, 12);
  });

  it("detects edge-edge contact of crossed boxes", () => {
    const tiltA = new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), Math.PI / 4);
    const tiltB = new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), Math.PI / 4);
    const gap = Math.SQRT2 - 0.01;
    const out = collide(
      cube,
      pose(new Vector3(), tiltA),
      cube,
      pose(new Vector3(0, gap, 0), tiltB),
    );
    expect(out.count).toBe(1);
    expect(out.normal.equals(yAxis, 1e-9)).toBe(true);
    expect(out.separation[0]).toBeCloseTo(-0.01, 9);
    expectConsistent(out);
  });

  it("reports nothing for separated boxes beyond the speculative distance", () => {
    expect(collide(cube, pose(new Vector3()), cube, pose(new Vector3(0, 1.05, 0))).count).toBe(0);
    expect(collide(cube, pose(new Vector3()), cube, pose(new Vector3(0, 1.01, 0))).count).toBe(4);
  });
});
