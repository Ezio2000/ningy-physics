import { describe, expect, it } from "vitest";
import { ValidationError } from "@ningy/physics-core";
import { BoxShape } from "@ningy/physics-collision";
import { Quaternion, Vector3 } from "@ningy/physics-math";
import { PhysicsWorld3D, decodeWorldState, encodeWorldState } from "@ningy/physics-world";
import {
  COLLIDED_ABOVE,
  COLLIDED_SIDES,
  type CharacterController,
  createCharacter,
} from "@ningy/physics-character";

const clock = () => 0;
const DT = 1 / 60;
const G = 10;

function level(): PhysicsWorld3D {
  const world = new PhysicsWorld3D({ gravity: [0, -G, 0], clock });
  const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
  world.createCollider(ground, { shape: new BoxShape({ x: 50, y: 0.5, z: 50 }) });
  return world;
}

function staticBox(
  world: PhysicsWorld3D,
  position: readonly [number, number, number],
  half: readonly [number, number, number],
  orientation?: Quaternion,
) {
  const body = world.createBody({
    type: "static",
    position,
    ...(orientation ? { orientation } : {}),
  });
  world.createCollider(body, { shape: new BoxShape({ x: half[0], y: half[1], z: half[2] }) });
  return body;
}

/** Walks with horizontal velocity (vx, vz) for `seconds`, applying gravity; returns all collision flags. */
function walk(
  world: PhysicsWorld3D,
  character: CharacterController,
  vx: number,
  vz: number,
  seconds: number,
): number {
  let vy = 0;
  let flags = 0;
  for (let i = 0; i < Math.round(seconds / DT); i++) {
    vy = character.isGrounded ? 0 : vy - G * DT;
    const result = character.move([vx * DT, vy * DT, vz * DT], DT);
    flags |= result.collisions;
    world.simulate();
  }
  return flags;
}

const feet = (character: CharacterController) => character.getPosition().y - 0.9;

describe("character controller", () => {
  it("walks on flat ground at the commanded speed and stays grounded", () => {
    const world = level();
    const character = createCharacter(world, { position: [0, 1, 0], radius: 0.3, height: 1.8 });
    walk(world, character, 0, 0, 1);
    expect(character.isGrounded).toBe(true);
    expect(feet(character)).toBeGreaterThan(0);
    expect(feet(character)).toBeLessThan(0.03);
    walk(world, character, 2, 0, 2);
    expect(character.getPosition().x).toBeCloseTo(4, 2);
    // The kinematic body follows the controller.
    expect(world.getPosition(character.body).x).toBeCloseTo(character.getPosition().x, 6);
  });

  it("starts a jump smaller than the skin width instead of snapping back", () => {
    const world = new PhysicsWorld3D({ gravity: [0, -G, 0], clock, timeStep: 1 / 240 });
    const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
    world.createCollider(ground, { shape: new BoxShape({ x: 50, y: 0.5, z: 50 }) });
    const character = createCharacter(world, { position: [0, 0.91, 0], radius: 0.3, height: 1.8 });
    const result = character.move([0, 4 / 240, 0], 1 / 240);
    world.simulate();
    expect(result.isGrounded).toBe(false);
    expect(character.getPosition().y).toBeCloseTo(0.91 + 4 / 240, 9);
    expect(world.getPosition(character.body).y).toBeCloseTo(0.91 + 4 / 240, 9);
  });

  it("stops at walls and slides along them", () => {
    const world = level();
    staticBox(world, [3, 1, 0], [0.5, 1, 5]);
    const character = createCharacter(world, { position: [0, 1, 0], radius: 0.3, height: 1.8 });
    walk(world, character, 0, 0, 0.5);
    const flags = walk(world, character, 2, 1, 3);
    const p = character.getPosition();
    expect(flags & COLLIDED_SIDES).toBe(COLLIDED_SIDES);
    // Wall face at x = 2.5, capsule radius 0.3.
    expect(p.x).toBeLessThan(2.2);
    expect(p.x).toBeGreaterThan(2.15);
    // The tangential component (1 m/s along z) is kept.
    expect(p.z).toBeCloseTo(3, 1);
  });

  it("climbs walkable slopes and is blocked by steep ones", () => {
    const climb = (degrees: number) => {
      const world = level();
      const angle = (degrees * Math.PI) / 180;
      // A ramp rising along +x from x = 1.
      const ramp = new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), angle);
      const length = 10;
      staticBox(
        world,
        [1 + (length / 2) * Math.cos(angle), (length / 2) * Math.sin(angle) - 0.25, 0],
        [length / 2, 0.25 / Math.cos(angle), 3],
        ramp,
      );
      const character = createCharacter(world, {
        position: [0, 1, 0],
        radius: 0.3,
        height: 1.8,
        stepHeight: 0.1,
      });
      walk(world, character, 0, 0, 0.5);
      walk(world, character, 2, 0, 3);
      return character.getPosition();
    };
    const gentle = climb(25);
    expect(gentle.x).toBeGreaterThan(4);
    expect(feet({ getPosition: () => gentle } as never)).toBeGreaterThan(1.2);
    const steep = climb(60);
    expect(steep.x).toBeLessThan(1.5);
    expect(feet({ getPosition: () => steep } as never)).toBeLessThan(0.3);
  });

  it("climbs stairs within the step height and not above it", () => {
    const stairs = (rise: number) => {
      const world = level();
      for (let i = 0; i < 5; i++) {
        staticBox(world, [2 + i * 0.4 + 2, (rise * (i + 1)) / 2, 0], [2, (rise * (i + 1)) / 2, 2]);
      }
      const character = createCharacter(world, {
        position: [0, 1, 0],
        radius: 0.3,
        height: 1.8,
        stepHeight: 0.3,
      });
      walk(world, character, 0, 0, 0.5);
      walk(world, character, 1.5, 0, 3);
      return { feet: feet(character), grounded: character.isGrounded };
    };
    const low = stairs(0.2);
    expect(low.feet).toBeGreaterThan(0.2 * 4);
    expect(low.grounded).toBe(true);
    const high = stairs(0.5);
    expect(high.feet).toBeLessThan(0.05);
  });

  it("falls off ledges and hits ceilings", () => {
    const world = level();
    staticBox(world, [0, 1, 0], [1, 1, 1]);
    staticBox(world, [5, 4, 0], [2, 0.5, 2]);
    const character = createCharacter(world, { position: [0, 2.95, 0], radius: 0.3, height: 1.8 });
    walk(world, character, 0, 0, 0.3);
    expect(character.isGrounded).toBe(true);
    walk(world, character, 2, 0, 1.5);
    // Walked off the 2 m block and landed on the ground.
    expect(character.isGrounded).toBe(true);
    expect(feet(character)).toBeLessThan(0.05);
    // Jump into the slab above (its underside at y = 3.5).
    let vy = 8;
    let flags = 0;
    for (let i = 0; i < 40; i++) {
      vy -= G * DT;
      const result = character.move([0, vy * DT, 0], DT);
      flags |= result.collisions;
      if ((result.collisions & COLLIDED_ABOVE) !== 0) vy = Math.min(vy, 0);
      world.simulate();
    }
    expect(flags & COLLIDED_ABOVE).toBe(COLLIDED_ABOVE);
    expect(character.getPosition().y + 0.9).toBeLessThan(3.5);
  });

  it("pushes dynamic boxes and carries what lands on it", () => {
    const world = level();
    const crate = world.createBody({ position: [2, 0.5, 0] });
    world.createCollider(crate, { shape: new BoxShape({ x: 0.5, y: 0.5, z: 0.5 }), density: 50 });
    const character = createCharacter(world, { position: [0, 1, 0], radius: 0.3, height: 1.8 });
    walk(world, character, 0, 0, 0.3);
    walk(world, character, 1.5, 0, 2);
    expect(world.getPosition(crate).x).toBeGreaterThan(2.5);
    // A box dropped on the character's head rests on it.
    const hat = world.createBody({ position: [character.getPosition().x, 3, 0] });
    world.createCollider(hat, { shape: new BoxShape({ x: 0.2, y: 0.1, z: 0.2 }) });
    walk(world, character, 0, 0, 1.5);
    expect(world.getPosition(hat).y).toBeGreaterThan(character.getPosition().y + 0.9);
    expect(() => createCharacter(world, { position: [0, 0, 0], radius: 0.5, height: 0.8 })).toThrow(
      ValidationError,
    );
  });

  it("stays blocked by a wall when a low ceiling stops the step attempt", () => {
    const world = level();
    staticBox(world, [1, 0.95, 0], [0.1, 0.95, 5]);
    // Ceiling underside at y = 1.9, just above the capsule top (1.81).
    staticBox(world, [0, 2, 0], [5, 0.1, 5]);
    const character = createCharacter(world, { position: [0, 0.91, 0], radius: 0.3, height: 1.8 });
    character.move([0, -0.01, 0], DT);
    expect(character.isGrounded).toBe(true);
    const result = character.move([5, 0, 0], DT);
    expect(result.collisions & COLLIDED_SIDES).toBe(COLLIDED_SIDES);
    expect(character.getPosition().x).toBeLessThan(0.6 + 1e-3);
  });
});

describe("character state", () => {
  it("joins world snapshots when registered and continues bit for bit", () => {
    const make = () => {
      const world = level();
      staticBox(world, [3, 0.1, 0], [0.5, 0.1, 2]);
      const character = createCharacter(world, { position: [0, 1, 0], radius: 0.3, height: 1.8 });
      world.registerStateExtension("player", character);
      return { world, character };
    };
    const a = make();
    walk(a.world, a.character, 1.5, 0.2, 0.5);
    const saved = a.world.saveState();
    walk(a.world, a.character, 1.5, 0.2, 1.5);
    const expected = encodeWorldState(a.world.saveState());
    const b = make();
    b.world.loadState(decodeWorldState(encodeWorldState(saved), 3));
    expect(b.character.isGrounded).toBe(true);
    walk(b.world, b.character, 1.5, 0.2, 1.5);
    expect(encodeWorldState(b.world.saveState())).toEqual(expected);
    expect(() =>
      b.character.loadState({ position: [0, 0], groundNormal: [0, 1, 0], isGrounded: true }),
    ).toThrow(ValidationError);
  });
});
