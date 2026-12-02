import { expect, it } from "vitest";
import { Bodies2D, Bodies3D } from "@ningy/physics-dynamics";
import { ContactBatch } from "@ningy/physics-constraints";
import { Configuration } from "@ningy/physics-config";
import { solveContacts2D, solveContacts3D, solverParameters } from "@ningy/physics-solver";
const s = new Configuration(solverParameters).resolve();
const geometry = {
  a: 0,
  b: 1,
  nx: 1,
  ny: 0,
  nz: 0,
  feature: 0,
  subshapeA: 0,
  subshapeB: 0,
  rax: 1,
  ray: 0,
  raz: 0,
  rbx: -1,
  rby: 0,
  rbz: 0,
  depth: 0,
  friction: 0.5,
  restitution: 1,
  sensor: false,
};
it("reproduces an elastic unequal-mass collision", () => {
  const b = new Bodies2D();
  b.add(0, { mass: 1, velocity: [4, 0] });
  b.add(1, { mass: 3 });
  const c = new ContactBatch();
  c.begin();
  c.touch(geometry, b.index, b.data.fields);
  c.end();
  solveContacts2D(b, c, s);
  expect(b.state(0).velocity[0]).toBeCloseTo(-2, 12);
  expect(b.state(1).velocity[0]).toBeCloseTo(2, 12);
});
it("bounds spatial friction by the normal impulse and transfers spin", () => {
  const b = new Bodies3D();
  b.add(0, { velocity: [4, -2, 1], inertia: 0.4 });
  b.add(1, { type: "static" });
  const c = new ContactBatch();
  c.begin();
  c.touch(
    { ...geometry, nx: 0, ny: -1, restitution: 0, rax: 0, ray: -1, rbx: 0 },
    b.index,
    b.data.fields,
  );
  c.end();
  solveContacts3D(b, c, s);
  const f = c.data.fields;
  expect(Math.hypot(f.tx[0]!, f.ty[0]!, f.tz[0]!)).toBeCloseTo(1, 12);
  expect(b.state(0).velocity[1]).toBe(0);
  expect(b.state(0).angularVelocity[2]).toBeLessThan(0);
});
