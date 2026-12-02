import { it, expect } from "vitest";
import {
  createWorld2D,
  createWorld3D,
  PhysicsWorld3D,
  ParticleSystem3D,
  ParticleSystem2D,
  connectParticles,
  connectParticles2D,
  connectedParticles,
  connectedParticles2D,
  Fluid2D,
  CapsuleCharacter,
  createRagdoll,
  connectArticulation,
  connectedArticulation,
  halfSpace3D,
  circle,
  saveWorld,
  openWorld,
  BackendRegistry,
  javascriptBackend,
  ConstraintRegistry,
} from "@ningy/physics";

it("rebuilds planar particle stages and custom shape factories against independent world state", () => {
  const w = createWorld2D(),
    p = new ParticleSystem2D();
  p.create({ position: [0, 1] });
  new Fluid2D(p);
  connectParticles2D(w, p, { name: "water" });
  const parse = (v: unknown) => Number(v);
  w.shapes.register("disk", parse, circle);
  w.createBody({ shape: w.shapes.create("disk", 0.2), position: [5, 1] });
  w.step();
  const r = w.restart().restart();
  expect(connectedParticles2D(r, "water")).not.toBe(p);
  expect(r.shapes.create("disk", 0.3).geometry).toEqual(circle(0.3));
  r.shapes.register("other", parse, circle);
  expect(() => w.shapes.create("other", 0.2)).toThrow();
  r.step();
  w.step();
  expect(r.snapshot()).toEqual(w.snapshot());
  connectedParticles2D(r, "water").create({ position: [2, 1] });
  expect(p.size).toBe(1);
});
it("reinstalls a character, an articulated model and a particle backend through an ordinary live restart", () => {
  const backends = new BackendRegistry();
  let created = 0;
  backends.register("custom/live", 1, () => {
    created++;
    let calls = 0;
    return {
      kind: "custom/live",
      advance(p, n, h, m, s) {
        calls++;
        javascriptBackend.advance(p, n, h, m, s);
      },
      state: {
        capture: () => calls,
        restore: (v) => {
          calls = Number(v);
        },
      },
    };
  });
  const w = createWorld3D({ frequency: 120 }, { backends }),
    p = new ParticleSystem3D({ computeBackend: "custom/live" }, {}, backends);
  p.create({ position: [4, 2, 0] });
  connectParticles(w, p, { name: "drops" });
  w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  CapsuleCharacter.create(w, "actor", { position: [3, 1, 0] });
  const rig = createRagdoll();
  connectArticulation(w, "tree", rig);
  for (let i = 0; i < 5; i++) w.step();
  const r = w.restart();
  expect(created).toBeGreaterThanOrEqual(2);
  expect(connectedParticles(r, "drops")).not.toBe(p);
  expect(connectedArticulation(r, "tree")).not.toBe(rig);
  expect(r.getExtension("actor")).not.toBe(w.getExtension("actor"));
  for (let i = 0; i < 5; i++) {
    w.step();
    r.step();
  }
  expect(r.snapshot()).toEqual(w.snapshot());
  const loaded = openWorld(saveWorld(w), { algorithms3D: { backends } });
  expect(loaded).toBeInstanceOf(PhysicsWorld3D);
});
it("preserves custom constraint registrations without sharing subsequent registrations", () => {
  const types = new ConstraintRegistry();
  types.register(
    "offset",
    1,
    () => 1,
    () => {},
  );
  const w = createWorld2D({}, { constraintRegistry: types }),
    r = w.restart();
  expect(r.constraintTypes).not.toBe(w.constraintTypes);
  r.constraintTypes.register(
    "later",
    1,
    () => 1,
    () => {},
  );
  expect(() =>
    w.constraintTypes.register(
      "later",
      1,
      () => 1,
      () => {},
    ),
  ).not.toThrow();
});
