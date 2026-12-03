import { describe, expect, it } from "vitest";
import { ValidationError } from "@ningy/physics-core";
import { BoxShape } from "@ningy/physics-collision";
import { PhysicsWorld3D, decodeWorldState, encodeWorldState } from "@ningy/physics-world";
import { type WheelDescriptor, createVehicle } from "@ningy/physics-vehicle";

const clock = () => 0;
const G = 10;
const MASS = 1000;
const STIFFNESS = 25000;
const WHEELBASE = 2.8;

/** A 1000 kg, 2 × 0.5 × 4 m car on flat ground; rear-wheel drive, front steering. */
function car(options: { velocity?: readonly [number, number, number]; friction?: number } = {}) {
  const world = new PhysicsWorld3D({ gravity: [0, -G, 0], clock, timeStep: 1 / 120 });
  const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
  world.createCollider(ground, { shape: new BoxShape({ x: 200, y: 0.5, z: 200 }) });
  const chassis = world.createBody({
    position: [0, 0.95, 0],
    ...(options.velocity ? { linearVelocity: options.velocity } : {}),
  });
  world.createCollider(chassis, {
    shape: new BoxShape({ x: 1, y: 0.25, z: 2 }),
    density: MASS / 4,
  });
  const wheel = (x: number, z: number): WheelDescriptor => ({
    position: [x, -0.25, z],
    radius: 0.35,
    restLength: 0.4,
    stiffness: STIFFNESS,
    damping: 4000,
    friction: options.friction ?? 1,
    isDriven: z < 0,
    isSteered: z > 0,
    rollInfluence: 0.2,
  });
  const vehicle = createVehicle(world, {
    chassis,
    wheels: [
      wheel(0.9, WHEELBASE / 2),
      wheel(-0.9, WHEELBASE / 2),
      wheel(0.9, -WHEELBASE / 2),
      wheel(-0.9, -WHEELBASE / 2),
    ],
  });
  return { world, chassis, vehicle };
}

function run(world: PhysicsWorld3D, seconds: number): void {
  for (let i = 0; i < Math.round(seconds * 120); i++) world.simulate();
}

describe("raycast vehicle", () => {
  it("settles at the suspension equilibrium M·g / (4k), sleeps parked and wakes on throttle", () => {
    const { world, chassis, vehicle } = car();
    run(world, 3);
    for (let i = 0; i < 4; i++) {
      const wheel = vehicle.getWheel(i);
      expect(wheel.isInContact).toBe(true);
      expect(0.4 - wheel.suspensionLength).toBeCloseTo((MASS * G) / (4 * STIFFNESS), 3);
      expect(Math.abs(wheel.suspensionForce / ((MASS * G) / 4) - 1)).toBeLessThan(1e-3);
    }
    expect(Math.abs(vehicle.forwardSpeed())).toBeLessThan(1e-6);
    expect(world.isAwake(chassis)).toBe(false);
    vehicle.setEngineForce(1000);
    world.simulate();
    expect(world.isAwake(chassis)).toBe(true);
    expect(vehicle.forwardSpeed()).toBeGreaterThan(0);
  });

  it("wakes a parked vehicle when its ground is removed", () => {
    const { world, chassis } = car();
    run(world, 3);
    expect(world.isAwake(chassis)).toBe(false);
    const ground = world.raycast([0, 0.5, 0], [0, -1, 0], 2)!.body;
    world.destroyBody(ground);
    run(world, 1);
    expect(world.isAwake(chassis)).toBe(true);
    expect(world.getPosition(chassis).y).toBeLessThan(0);
  });

  it("accelerates at F / M and rolls its wheels at v / r", () => {
    const { world, vehicle } = car();
    run(world, 1);
    vehicle.setEngineForce(4000);
    run(world, 1);
    expect(vehicle.forwardSpeed()).toBeGreaterThan(4 * 0.97);
    expect(vehicle.forwardSpeed()).toBeLessThan(4 * 1.03);
    // Spin follows the contact-point velocity, which differs slightly from
    // the centre-of-mass speed while the body pitches.
    expect(vehicle.getWheel(2).spinRate / (vehicle.forwardSpeed() / 0.35)).toBeCloseTo(1, 1);
    expect(vehicle.getWheel(2).isSliding).toBe(false);
  });

  it("brakes to a stop within v² / (2a)", () => {
    const { world, chassis, vehicle } = car({ velocity: [0, 0, 10] });
    run(world, 0.5);
    const start = world.getPosition(chassis).z;
    const speed = vehicle.forwardSpeed();
    vehicle.setBrake(1500);
    run(world, 4);
    expect(Math.abs(vehicle.forwardSpeed())).toBeLessThan(0.01);
    const expected = (speed * speed) / (2 * ((4 * 1500) / MASS));
    const distance = world.getPosition(chassis).z - start;
    expect(distance).toBeGreaterThan(expected * 0.9);
    expect(distance).toBeLessThan(expected * 1.1);
  });

  it("turns with the low-speed yaw rate v·tan(δ) / L", () => {
    const { world, chassis, vehicle } = car({ velocity: [0, 0, 5] });
    run(world, 0.5);
    vehicle.setSteering(0.2);
    run(world, 1.5);
    const yawRate = world.getAngularVelocity(chassis).y;
    const expected = (vehicle.forwardSpeed() * Math.tan(0.2)) / WHEELBASE;
    expect(yawRate).toBeGreaterThan(expected * 0.85);
    expect(yawRate).toBeLessThan(expected * 1.15);
  });

  it("limits traction to the friction circle", () => {
    const { world, vehicle } = car({ friction: 0.5 });
    run(world, 1);
    vehicle.setEngineForce(50000);
    run(world, 1);
    // Two driven wheels carry roughly half the weight: a ≤ μ·g·(rear share).
    expect(vehicle.getWheel(2).isSliding).toBe(true);
    expect(vehicle.forwardSpeed()).toBeLessThan(0.5 * G * 0.7);
    expect(vehicle.forwardSpeed()).toBeGreaterThan(0.5 * G * 0.4);
  });

  it("ignores chassis colliders added after the vehicle was created", () => {
    const { world, chassis, vehicle } = car();
    // A skid plate right below the front-left hardpoint (local [0.9, -0.25, 1.4]).
    world.createCollider(chassis, {
      shape: new BoxShape({ x: 0.05, y: 0.05, z: 0.05 }),
      position: [0.9, -0.5, WHEELBASE / 2],
    });
    world.simulate();
    const wheel = vehicle.getWheel(0);
    expect(wheel.isInContact).toBe(true);
    // The ray reaches the ground (y = 0), not the skid plate (top at y = 0.5).
    expect(wheel.contactPoint.y).toBeCloseTo(0, 6);
  });

  it("validates its descriptor and can be removed", () => {
    const { world, chassis, vehicle } = car();
    expect(() => createVehicle(world, { chassis, wheels: [] })).toThrow(ValidationError);
    expect(() =>
      createVehicle(world, {
        chassis,
        wheels: [{ position: [0, 0, 0], radius: 0, restLength: 0.3, stiffness: 1, damping: 1 }],
      }),
    ).toThrow(ValidationError);
    expect(() => vehicle.getWheel(9)).toThrow(RangeError);
    vehicle.dispose();
    expect(world.pipeline.has(`vehicle.${chassis}`)).toBe(false);
  });
});

/**
 * A rotation-locked 10 kg chassis on one wheel above a free-floating,
 * rotation-locked 1 kg platform (no gravity: the suspension is preloaded by
 * placement). The tyre's side axis is world x.
 */
function platformRig(chassisVelocity: readonly [number, number, number]) {
  const world = new PhysicsWorld3D({ gravity: [0, 0, 0], clock });
  const platform = world.createBody({ position: [0, 0.4, 0], lockRotation: true });
  world.createCollider(platform, { shape: new BoxShape({ x: 5, y: 0.1, z: 5 }), density: 0.05 });
  const chassis = world.createBody({
    position: [0, 1, 0],
    linearVelocity: chassisVelocity,
    lockRotation: true,
  });
  world.createCollider(chassis, { shape: new BoxShape({ x: 0.5, y: 0.25, z: 0.5 }), density: 20 });
  const vehicle = createVehicle(world, {
    chassis,
    wheels: [
      {
        position: [0, -0.25, 0],
        radius: 0.2,
        restLength: 0.3,
        stiffness: 1000,
        damping: 0,
        friction: 10,
      },
    ],
  });
  return { world, chassis, platform, vehicle };
}

describe("vehicle on a dynamic ground body", () => {
  it("shares the tyre impulse with the ground body without creating momentum", () => {
    const { world, chassis, platform } = platformRig([1, 0, 0]);
    world.simulate();
    const vChassis = world.getLinearVelocity(chassis).x;
    const vPlatform = world.getLinearVelocity(platform).x;
    expect(10 * vChassis + vPlatform).toBeCloseTo(10, 9);
    // Enough traction to cancel the slip: both move at the common velocity.
    expect(vChassis).toBeCloseTo(10 / 11, 6);
    expect(vPlatform).toBeCloseTo(10 / 11, 6);
  });
});

describe("vehicle state", () => {
  it("is saved with the world and continues bit for bit after loading", () => {
    const drive = (vehicle: ReturnType<typeof car>["vehicle"], step: number) => {
      vehicle.setEngineForce(step < 90 ? 3000 : 0);
      vehicle.setSteering(step > 60 ? 0.3 : 0);
      vehicle.setBrake(step > 150 ? 2000 : 0);
    };
    const a = car();
    for (let step = 0; step < 120; step++) {
      drive(a.vehicle, step);
      a.world.simulate();
    }
    const saved = a.world.saveState();
    for (let step = 120; step < 200; step++) {
      drive(a.vehicle, step);
      a.world.simulate();
    }
    const expected = encodeWorldState(a.world.saveState());
    const b = car();
    b.world.loadState(decodeWorldState(encodeWorldState(saved), 3));
    expect(b.vehicle.getWheel(2).spinAngle).toBe(
      (saved.extensions[0]!.state as { wheels: { spinAngle: number }[] }).wheels[2]!.spinAngle,
    );
    for (let step = 120; step < 200; step++) {
      drive(b.vehicle, step);
      b.world.simulate();
    }
    expect(encodeWorldState(b.world.saveState())).toEqual(expected);
    b.vehicle.dispose();
    expect(b.world.saveState().extensions).toEqual([]);
  });
});
