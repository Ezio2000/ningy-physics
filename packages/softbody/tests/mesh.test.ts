import { expect, it } from "vitest";
import { SoftMesh } from "@ningy/physics-softbody";
import { ParticleSystem3D } from "@ningy/physics-particles";
it("supports a pinned rope and releases all owned vertices", () => {
  const p = new ParticleSystem3D(),
    rope = SoftMesh.rope(p, { start: [0, 1, 0], end: [0, 0, 0], segments: 8, iterations: 16 });
  for (let i = 0; i < 600; i++) p.step(1 / 240);
  expect(p.state(rope.vertices[0]!).position).toEqual([0, 1, 0]);
  expect(Math.abs(p.state(rope.vertices[8]!).position[1])).toBeLessThan(0.003);
  rope.dispose();
  rope.dispose();
  expect(p.size).toBe(0);
});
it("forms a shear-resistant cloth, retires deleted edges, and preserves unrelated recycled particles", () => {
  const p = new ParticleSystem3D(),
    cloth = SoftMesh.cloth(p, { origin: [0, 1, 0], columns: 3, rows: 3, spacing: 0.2 });
  expect(cloth.constraintCount).toBe(20);
  p.destroy(cloth.vertices[4]!);
  expect(cloth.constraintCount).toBe(12);
  const other = p.create({ position: [10, 0, 0] });
  p.step(0.01);
  cloth.dispose();
  expect(p.size).toBe(1);
  expect(p.has(other)).toBe(true);
});
