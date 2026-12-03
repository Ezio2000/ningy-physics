import { expect, it } from "vitest";
import {
  createWorld2D,
  createWorld3D,
  circle,
  sphere,
  halfSpace2D,
  halfSpace3D,
} from "@ningy/physics";
it("drops a ball from five metres and keeps it at rest for another 2000 ticks", () => {
  const w = createWorld3D({ timeStep: 1 / 120, substeps: 2 });
  const floor = w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) }),
    b = w.createBody({ shape: sphere(0.5), position: [0, 5, 0] });
  for (let i = 0; i < 240; i++) w.step();
  const first = w.getBody(b);
  for (let i = 0; i < 2000; i++) w.step();
  expect(w.getBody(b)).toEqual(first);
  expect(first.position[1]).toBeCloseTo(0.499, 5);
  expect(first.velocity).toEqual([0, 0, 0]);
  expect(w.getContacts()[0]!.b).toBe(floor);
  expect(w.raycast([0, 2, 0], [0, -1, 0])?.body).toBe(b);
  w.destroyBody(b);
  expect(w.contactCount).toBe(0);
  expect(w.raycast([0, 2, 0], [0, -1, 0])?.body).toBe(floor);
});
it("models a sensor crossing without mechanical response", () => {
  const w = createWorld2D({ gravity: [0, 0], timeStep: 0.1 });
  w.createBody({ type: "static", shape: circle(0.6), collider: { sensor: true } });
  const b = w.createBody({ position: [-1, 0], velocity: [1, 0], shape: circle(0.25) });
  let seen = false;
  for (let i = 0; i < 30; i++) {
    w.step();
    if (w.getContacts().some((c) => c.sensor)) seen = true;
  }
  expect(seen).toBe(true);
  expect(w.getBody(b).position[0]).toBeCloseTo(2);
  expect(w.getBody(b).velocity[0]).toBe(1);
});
it("supports a four-disk column and separates overlapping bodies without adding energy", () => {
  const w = createWorld2D({ timeStep: 1 / 120, substeps: 2 });
  w.createBody({ type: "static", shape: halfSpace2D([0, 1]) });
  const balls = Array.from({ length: 4 }, (_, i) =>
    w.createBody({ position: [0, i + 0.5], shape: circle(0.5) }),
  );
  for (let i = 0; i < 600; i++) w.step();
  balls.forEach((b, i) => {
    const s = w.getBody(b);
    expect(s.position[1]).toBeGreaterThan(i + 0.492);
    expect(Math.abs(s.velocity[1])).toBeLessThan(0.001);
  });
});
