import { expect, it } from "vitest";
import { CapsuleCharacter } from "@ningy/physics-character";
import { createWorld3D } from "@ningy/physics-world";
import { halfSpace3D, box3D, sphere } from "@ningy/physics-geometry";
import { Vector3 } from "@ningy/physics-math";
function floor() {
  const w = createWorld3D({ timeStep: 1 / 120 });
  w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  return w;
}
it("steps onto short risers and slides along a tall wall under the same input", () => {
  for (const height of [0.2, 0.65]) {
    const w = floor();
    w.createBody({
      type: "static",
      shape: box3D([1, height / 2, 4]),
      position: [2, height / 2, 0],
    });
    const c = CapsuleCharacter.create(w, "walker", { position: [0, 0.9, 0] });
    c.setDesiredVelocity([2, 0, 0.5]);
    for (let i = 0; i < 150; i++) w.step();
    if (height === 0.2) {
      expect(c.position[0]).toBeGreaterThan(2);
      expect(c.position[1]).toBeCloseTo(1.1, 2);
    } else {
      expect(c.position[0]).toBeLessThan(0.7);
      expect(c.position[1]).toBeCloseTo(0.9, 2);
    }
    expect(c.position[2]).toBeGreaterThan(0.5);
  }
});
it("recovers deep overlap and carries both motion modes on a moving platform", () => {
  for (const mode of ["kinematic", "dynamic"] as const) {
    const w = createWorld3D({ timeStep: 1 / 120 });
    const platform = w.createBody({
      type: "kinematic",
      shape: box3D([4, 0.3, 3]),
      velocity: [1, 0, 0],
    });
    const c = CapsuleCharacter.create(w, "passenger", {
      mode,
      position: [0, mode === "kinematic" ? 1 : 1.2, 0],
    });
    for (let i = 0; i < 120; i++) w.step();
    expect(c.ground?.body).toBe(platform);
    expect(c.position[0]).toBeCloseTo(1, 1);
    expect(c.position[1]).toBeCloseTo(1.2, 2);
    c.jump(4);
    let max = c.position[1];
    for (let i = 0; i < 115; i++) {
      w.step();
      max = Math.max(max, c.position[1]);
    }
    expect(max).toBeGreaterThan(1.9);
    expect(c.ground?.body).toBe(platform);
  }
});
it("distinguishes walkable slopes and recovers against a corner", () => {
  for (const degrees of [20, 60]) {
    const w = createWorld3D({ timeStep: 1 / 120 }),
      a = (degrees * Math.PI) / 180,
      n: Vector3 = [-Math.sin(a), Math.cos(a), 0];
    w.createBody({ type: "static", shape: halfSpace3D(n) });
    const c = CapsuleCharacter.create(w, "climber", {
      position: [0, 0.55 + 0.35 / Math.cos(a), 0],
      settings: { stepOffset: 0 },
    });
    c.setDesiredVelocity([1, 0, 0]);
    for (let i = 0; i < 75; i++) w.step();
    if (degrees === 20) {
      expect(c.ground).toBeDefined();
      expect(c.position[0]).toBeGreaterThan(0.35);
      expect(c.position[1]).toBeGreaterThan(1);
    } else {
      expect(c.ground).toBeUndefined();
      expect(c.position[0]).toBeLessThan(0.2);
    }
  }
  const w = floor();
  w.createBody({ type: "static", shape: halfSpace3D([1, 0, 0]) });
  const c = CapsuleCharacter.create(w, "embedded", { position: [0.12, 0.7, 0] });
  w.step();
  expect(c.position[0]).toBeGreaterThan(0.34);
  expect(c.position[1]).toBeGreaterThan(0.89);
});
it("pushes movable objects and disconnects a controller when its capsule is destroyed", () => {
  const w = floor(),
    c = CapsuleCharacter.create(w, "walker", { position: [0, 0.9, 0] }),
    box = w.createBody({ shape: sphere(0.3), position: [1, 0.3, 0], mass: 2 });
  c.setDesiredVelocity([2, 0, 0]);
  for (let i = 0; i < 90; i++) w.step();
  expect(w.getBody(box).position[0]).toBeGreaterThan(1.1);
  w.destroyBody(c.body);
  expect(w.getExtension("walker")).toBeUndefined();
  expect(() => w.step()).not.toThrow();
});
