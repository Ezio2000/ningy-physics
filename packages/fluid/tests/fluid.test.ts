import { describe, expect, it } from "vitest";
import { ValidationError } from "@ningy/physics-core";
import { BoxShape, SphereShape } from "@ningy/physics-collision";
import { PhysicsWorld3D, decodeWorldState, encodeWorldState } from "@ningy/physics-world";
import { ParticleSystem3 } from "@ningy/physics-particles";
import { PositionBasedFluid } from "@ningy/physics-fluid";

const clock = () => 0;
const SPACING = 0.1;

/** A static tank with inner floor at y = 0 and walls around x, z ∈ [−w, w]. */
function tank(world: PhysicsWorld3D, w: number): void {
  const wall = (position: [number, number, number], half: [number, number, number]) => {
    const body = world.createBody({ type: "static", position });
    world.createCollider(body, {
      shape: new BoxShape({ x: half[0], y: half[1], z: half[2] }),
      friction: 0.1,
    });
  };
  wall([0, -0.5, 0], [w + 1, 0.5, w + 1]);
  wall([w + 0.5, 1.5, 0], [0.5, 1.5, w + 1]);
  wall([-w - 0.5, 1.5, 0], [0.5, 1.5, w + 1]);
  wall([0, 1.5, w + 0.5], [w + 1, 1.5, 0.5]);
  wall([0, 1.5, -w - 0.5], [w + 1, 1.5, 0.5]);
}

describe("position based fluid", () => {
  it("settles a dam break in a tank with small density error and the expected depth", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock });
    tank(world, 0.4);
    const system = new ParticleSystem3({ substeps: 8 }).attach(world);
    const fluid = new PositionBasedFluid(system, { spacing: SPACING });
    // A 0.4 × 0.6 × 0.8 column in one half of the tank.
    const count = fluid.addBlock([-0.4, 0, -0.4], [0, 0.6, 0.4]);
    expect(count).toBe(4 * 6 * 8);
    for (let k = 0; k < 240; k++) world.simulate();
    const p = system.particles.columns.position;
    let top = 0;
    for (let k = 0; k < fluid.size; k++) {
      const i = fluid.particleAt(k);
      expect(Math.abs(p[i * 3]!)).toBeLessThan(0.4);
      expect(Math.abs(p[i * 3 + 2]!)).toBeLessThan(0.4);
      expect(p[i * 3 + 1]).toBeGreaterThan(0);
      top = Math.max(top, p[i * 3 + 1]!);
    }
    const error = fluid.densityError();
    expect(error.mean).toBeLessThan(0.02);
    expect(error.max).toBeLessThan(0.1);
    // Volume N·d³ spread over the 0.8 × 0.8 floor: 0.3 m deep (surface particles sit d/2 below).
    expect(top).toBeGreaterThan(0.3 * 0.8);
    expect(top).toBeLessThan(0.3 * 1.25);
  });

  it("exchanges momentum exactly with a free rigid body", () => {
    const world = new PhysicsWorld3D({ gravity: [0, 0, 0], clock });
    const box = world.createBody({ position: [1, 0, 0] });
    world.createCollider(box, { shape: new BoxShape({ x: 0.3, y: 0.3, z: 0.3 }), density: 200 });
    const system = new ParticleSystem3({ substeps: 8, gravity: [0, 0, 0] }).attach(world);
    const fluid = new PositionBasedFluid(system, { spacing: SPACING, viscosity: 0 });
    fluid.addBlock([-0.6, -0.2, -0.2], [0, 0.2, 0.2]);
    const p = system.particles.columns;
    for (let k = 0; k < fluid.size; k++) p.velocity[fluid.particleAt(k) * 3] = 3;
    const momentum = () => {
      let total = world.getMass(box) * world.getLinearVelocity(box).x;
      for (let k = 0; k < fluid.size; k++) {
        total += fluid.particleMass * system.particles.columns.velocity[fluid.particleAt(k) * 3]!;
      }
      return total;
    };
    const before = momentum();
    for (let k = 0; k < 60; k++) world.simulate();
    expect(world.getLinearVelocity(box).x).toBeGreaterThan(0.1);
    expect(momentum()).toBeCloseTo(before, 6);
  });

  it("floats a light sphere near the Archimedes depth and sinks a heavy box", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock });
    tank(world, 0.5);
    const system = new ParticleSystem3({ substeps: 8 }).attach(world);
    const fluid = new PositionBasedFluid(system, { spacing: SPACING });
    fluid.addBlock([-0.5, 0, -0.5], [0.5, 0.5, 0.5]);
    for (let k = 0; k < 60; k++) world.simulate();
    // A sphere (no preferred floating orientation, unlike a cube) of a quarter the fluid density.
    const radius = 0.15;
    const light = world.createBody({ position: [-0.2, 0.75, 0] });
    world.createCollider(light, { shape: new SphereShape(radius), density: 250 });
    const heavy = world.createBody({ position: [0.3, 0.8, 0] });
    world.createCollider(heavy, {
      shape: new BoxShape({ x: 0.1, y: 0.1, z: 0.1 }),
      density: 3000,
    });
    for (let k = 0; k < 240; k++) world.simulate();
    // Submerged depth below the free surface (top particle centres away
    // from the bodies, plus d/2), averaged over one second.
    const p = system.particles.columns.position;
    let submerged = 0;
    for (let k = 0; k < 60; k++) {
      world.simulate();
      let surface = 0;
      for (let f = 0; f < fluid.size; f++) {
        const i = fluid.particleAt(f);
        if (Math.abs(p[i * 3 + 2]!) > 0.3) surface = Math.max(surface, p[i * 3 + 1]! + SPACING / 2);
      }
      submerged += (surface - (world.getPosition(light).y - radius)) / 60;
    }
    // Archimedes: the cap of height c with c²(3R − c)/(4R³) = 1/4, c = 0.098 m.
    // The kernel (h = 0.2 m) is larger than the sphere, so the planar boundary
    // estimate is coarse: allow half a particle spacing.
    expect(Math.abs(submerged - 0.098)).toBeLessThan(SPACING / 2);
    // The heavy box sank to the floor (at most one particle layer under it).
    expect(world.getPosition(heavy).y).toBeLessThan(0.1 + SPACING);
  });

  it("keeps fluids created before any particle apart", () => {
    const system = new ParticleSystem3({ gravity: [0, 0, 0], substeps: 8 });
    const left = new PositionBasedFluid(system, { spacing: SPACING });
    const right = new PositionBasedFluid(system, { spacing: SPACING });
    expect(left.phase).not.toBe(right.phase);
    left.addBlock([-0.3, 0, 0], [-0.1, 0.1, 0.1]);
    right.addBlock([0.1, 0, 0], [0.3, 0.1, 0.1]);
    const v = system.particles.columns.velocity;
    for (let k = 0; k < left.size; k++) v[left.particleAt(k) * 3] = 2;
    for (let k = 0; k < right.size; k++) v[right.particleAt(k) * 3] = -2;
    for (let k = 0; k < 30; k++) system.step(1 / 60);
    // Different phases collide: the two slabs bounce instead of passing through.
    const x = system.particles.columns.position;
    let leftMax = -Infinity;
    let rightMin = Infinity;
    for (let k = 0; k < left.size; k++) leftMax = Math.max(leftMax, x[left.particleAt(k) * 3]!);
    for (let k = 0; k < right.size; k++) rightMin = Math.min(rightMin, x[right.particleAt(k) * 3]!);
    expect(leftMax).toBeLessThan(rightMin);
  });

  it("validates options", () => {
    const system = new ParticleSystem3();
    expect(() => new PositionBasedFluid(system, { spacing: 0 })).toThrow(ValidationError);
    expect(() => new PositionBasedFluid(system, { spacing: 0.1, restDensity: -1 })).toThrow(
      ValidationError,
    );
    for (const smoothing of [Infinity, 0, Number.NaN]) {
      expect(() => new PositionBasedFluid(system, { spacing: 0.1, smoothing })).toThrow(
        ValidationError,
      );
    }
  });
});

describe("fluid state", () => {
  it("continues bit for bit after loading a world with particles, cloth pins and fluid", () => {
    const make = () => {
      const world = new PhysicsWorld3D({ gravity: [0, -10, 0], clock });
      tank(world, 0.4);
      const system = new ParticleSystem3({ substeps: 4 }).attach(world);
      const fluid = new PositionBasedFluid(system, { spacing: SPACING });
      fluid.addBlock([-0.4, 0, -0.4], [0, 0.4, 0.4]);
      const floater = world.createBody({ position: [0.2, 0.6, 0] });
      world.createCollider(floater, { shape: new SphereShape(0.1), density: 400 });
      const anchor = system.particles.add({ position: [0.2, 1.2, 0], mass: 0.05, radius: 0.02 });
      system.attachments.attachToPoint(anchor, [0.2, 1.2, 0]);
      const hook = system.particles.add({ position: [0.2, 0.9, 0], mass: 0.05, radius: 0.02 });
      system.distances.add(system.particles.columns, anchor, hook, 1e-4);
      return { world, system, fluid };
    };
    const encode = (world: PhysicsWorld3D) => encodeWorldState(world.saveState());
    const a = make();
    for (let k = 0; k < 30; k++) a.world.simulate();
    const saved = a.world.saveState();
    for (let k = 0; k < 30; k++) a.world.simulate();
    const expected = encode(a.world);
    const b = make();
    b.world.loadState(decodeWorldState(encodeWorldState(saved), 3));
    for (let k = 0; k < 30; k++) b.world.simulate();
    expect(encode(b.world)).toEqual(expected);
    expect(b.fluid.densityError().max).toBe(a.fluid.densityError().max);
    // A world whose particle system has no fluid cannot take the state.
    const c = new PhysicsWorld3D({ gravity: [0, -10, 0], clock });
    new ParticleSystem3({ substeps: 4 }).attach(c);
    expect(() => c.loadState(decodeWorldState(encodeWorldState(saved), 3))).toThrow(
      ValidationError,
    );
  });
});
