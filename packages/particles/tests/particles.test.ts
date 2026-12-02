import { expect, it } from "vitest";
import { ParticleSystem3D, SpatialHash3D } from "@ningy/physics-particles";
import { SeededRandom } from "@ningy/physics-core";
it("recycles expired particles and preserves the swapped particle's state", () => {
  const p = new ParticleSystem3D({ gravity: [0, 0, 0] });
  const a = p.create({ position: [0, 0, 0], lifetime: 0.1 });
  const b = p.create({ position: [1, 0, 0], velocity: [2, 0, 0] });
  p.step(0.1);
  expect(p.has(a)).toBe(false);
  expect(p.row(b)).toBe(0);
  expect(p.state(b).position[0]).toBeCloseTo(1.2);
  const c = p.create({ position: [0, 0, 0], fixed: true });
  p.applyForce(c, [10, 0, 0]);
  p.step(0.1);
  expect(p.state(c).position).toEqual([0, 0, 0]);
});
it("matches O(n²) neighbor enumeration over signed cells, coincident points and hash collisions", () => {
  const h = new SpatialHash3D(),
    p = new ParticleSystem3D();
  const rng = new SeededRandom(31);
  for (let i = 0; i < 300; i++)
    p.create({
      position:
        i % 60 === 0 ? [0, 0, 0] : [rng.next() * 8 - 4, rng.next() * 8 - 4, rng.next() * 8 - 4],
    });
  const f = p.data.fields;
  h.rebuild(f, p.size, 0.8);
  const actual: string[] = [];
  h.forEachPair((a, b) => actual.push(a + "/" + b));
  const expected: string[] = [];
  for (let i = 0; i < p.size; i++)
    for (let j = i + 1; j < p.size; j++)
      if (Math.hypot(f.x[i]! - f.x[j]!, f.y[i]! - f.y[j]!, f.z[i]! - f.z[j]!) <= 0.8)
        expected.push(i + "/" + j);
  expect(actual.sort()).toEqual(expected.sort());
});
