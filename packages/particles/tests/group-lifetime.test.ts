import { expect, it } from "vitest";
import { ParticleSystem2D, ParticleSystem3D } from "../src/index.js";
it("applies group lifetimes at birth and preserves finite and unlimited overrides after restore", () => {
  const p = new ParticleSystem2D({ gravity: [0, 0], lifetime: 0.03 });
  p.create({ position: [0, 0] });
  p.create({ position: [1, 0], lifetime: "unlimited" });
  p.configuration.update({ lifetime: 0.08 });
  p.create({ position: [2, 0] });
  const restored = ParticleSystem2D.fromSnapshot(p.snapshot());
  for (const g of [p, restored]) {
    g.step(0.04);
    expect(g.size).toBe(2);
    g.step(0.05);
    expect(g.size).toBe(1);
    expect(g.data.fields.x[0]).toBe(1);
  }
  const a = new ParticleSystem3D({ lifetime: 0.1 }),
    b = a.create({ position: [0, 0, 0], lifetime: Infinity });
  a.create({ position: [1, 0, 0] });
  a.step(0.1);
  expect(a.size).toBe(1);
  expect(a.has(b)).toBe(true);
  expect(() => a.configuration.update({ lifetime: 0 })).toThrow();
});
