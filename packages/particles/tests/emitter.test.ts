import { it, expect } from "vitest";
import { ParticleEmitter, ParticleSystem3D } from "@ningy/physics-particles";
it("restores fractional emission, random velocity, age, expiration and slot reuse", () => {
  const p = new ParticleSystem3D({ gravity: [0, -1, 0] });
  new ParticleEmitter(p, { rate: 7, spread: 0.5, lifetime: 0.47 }, 294);
  p.step(0.24);
  expect(p.size).toBe(1);
  const copy = ParticleSystem3D.fromSnapshot(p.snapshot(), (group, kind, s) => {
    expect(kind).toBe("emitter");
    ParticleEmitter.fromSnapshot(group, s);
  });
  for (let i = 0; i < 100; i++) {
    p.step(0.03);
    copy.step(0.03);
  }
  expect(copy.snapshot()).toEqual(p.snapshot());
});

it.each([60, 120, 240])(
  "emits the requested integer rate at the one-second boundary at %i Hz",
  (hz) => {
    const group = new ParticleSystem3D(),
      emitter = new ParticleEmitter(group, { rate: 12, lifetime: 2 });
    for (let i = 0; i < hz; i++) group.step(1 / hz);
    expect(emitter.emitted).toBe(12);
    expect(group.size).toBe(12);
  },
);
