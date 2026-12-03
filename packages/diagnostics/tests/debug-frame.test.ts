import { expect, it } from "vitest";
import {
  createWorld2D,
  createWorld3D,
  halfSpace3D,
  box3D,
  sphere,
  circle,
  visitDebugGeometry,
  WorldProfiler,
  type DebugSegment,
  TriangleMesh,
} from "@ningy/physics";
it("streams geometry, world-space BVH nodes, anchors, impulses and body vectors", () => {
  const w = createWorld3D({
    gravity: [0, -10, 0],
    collision: { broadPhaseStrategy: "dynamic-aabb-tree" },
    timeStep: 0.01,
  });
  const a = w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) }),
    b = w.createBody({ position: [3, 0.5, 2], shape: box3D([0.5, 0.5, 0.5]) });
  const mesh = new TriangleMesh(
    [
      [0, 0, 0],
      [1, 0, 0],
      [0, 1, 0],
    ],
    [0, 1, 2],
  );
  w.createBody({ type: "static", position: [10, 0, 0], shape: mesh });
  w.createJoint({ kind: "revolute", bodyA: a, bodyB: b, anchorA: [3, 0.5, 2], anchorB: [0, 0, 0] });
  w.step();
  w.applyForce(b, [1, 2, 3]);
  const lines: DebugSegment[] = [];
  const layers = [
    "shape",
    "bounds",
    "bvh",
    "center",
    "velocity",
    "force",
    "contact",
    "impulse",
    "joint",
    "island",
  ] as const;
  visitDebugGeometry(w, (l) => lines.push(l), { layers });
  for (const layer of layers)
    expect(
      lines.some((l) => l.layer === layer),
      layer,
    ).toBe(true);
  const force = lines.find((l) => l.layer === "force" && l.body === b)!;
  expect(force.b.map((x, i) => x - force.a[i]!)).toEqual([1, 2, 3]);
  expect(w.inspectBroadPhase().length).toBe(3);
  const collider = w.inspectColliders().find((c) => c.body === b)!;
  expect(collider.bounds?.minX).toBeCloseTo(2.5);
  expect(w.inspectJoints()[0]!.frameB.position).toEqual(w.getBody(b).position);
});
it("accounts for actual buffer growth, stage samples and conserved momentum", () => {
  const w = createWorld2D({ gravity: [0, 0] });
  let clock = 0;
  w.startProfiling(() => ++clock);
  const p = new WorldProfiler(w, 4),
    base = p.sample().reservedBytes;
  for (let i = 0; i < 32; i++) w.createBody({ position: [i, 0], shape: circle(0.15) });
  w.step();
  const s = p.sample();
  expect(s.colliders).toBe(32);
  expect(s.reservedBytes).toBeGreaterThan(base);
  expect(s.allocationBytesPerSimulatedSecond).toBeGreaterThan(0);
  expect(s.linearMomentumDrift).toBe(0);
  expect(s.stagePercentiles.motion!.p50).toBe(1);
  w.step();
  expect(p.sample().allocationBytesPerSimulatedSecond).toBe(0);
  w.configure({ timeScale: 2 });
  w.step();
  expect(p.sample().parameterChanges).toBeGreaterThan(s.parameterChanges);
});
it("keeps debug sampling independent of rigid state and uses three wire circles for a sphere", () => {
  const w = createWorld3D({ gravity: [0, 0, 0] });
  w.createBody({ shape: sphere(1) });
  const before = w.snapshot(),
    lines: DebugSegment[] = [];
  visitDebugGeometry(w, (x) => lines.push(x), { segments: 8 });
  expect(lines.length).toBe(24);
  w.inspectBroadPhase();
  expect(w.snapshot()).toEqual(before);
});
