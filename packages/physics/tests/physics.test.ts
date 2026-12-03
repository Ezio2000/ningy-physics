import { describe, expect, it } from "vitest";
import {
  Shapes2D,
  Shapes3D,
  ValidationError,
  createWorld2D,
  createWorld3D,
  decodeWorldState,
  encodeWorldState,
  material,
  solverSchema,
} from "@ningy/physics";
import { createWorld3D as fromSubpath } from "@ningy/physics/d3";
import { createWorld2D as fromSubpath2 } from "@ningy/physics/d2";

describe("@ningy/physics entry", () => {
  it("creates worlds and shapes through factories", () => {
    const world = createWorld3D({ gravity: [0, -10, 0], solver: { velocityIterations: 12 } });
    expect(world.configuration.resolve(solverSchema).velocityIterations).toBe(12);
    const bouncy = material({ restitution: 0.5, friction: 0.2 });
    const body = world.createBody({ position: [0, 2, 0] });
    world.createCollider(body, { shape: Shapes3D.sphere(0.5), ...bouncy });
    world.createCollider(body, { shape: Shapes3D.box(0.5), position: [1, 0, 0] });
    world.createCollider(body, { shape: Shapes3D.box([0.1, 0.2, 0.3]), position: [-1, 0, 0] });
    world.createCollider(body, { shape: Shapes3D.capsule(0.5, 0.1), position: [0, 1, 0] });
    const tetra = Shapes3D.convexHull([[0, 0, 0], [1, 0, 0], [0, 1, 0], { x: 0, y: 0, z: 1 }]);
    expect(tetra.hull.faceCount).toBe(4);
    world.createCollider(body, { shape: tetra, position: [0, -2, 0] });
    expect(() => Shapes3D.convexHull([[0, 0, 0]])).toThrow(ValidationError);
    expect(world.getBodyColliders(body)).toHaveLength(5);
    expect(() => Shapes3D.box([1, 0, 1])).toThrow(ValidationError);
    expect(fromSubpath).toBe(createWorld3D);
  });

  it("creates 2D worlds and shapes through factories", () => {
    const world = createWorld2D({ gravity: [0, -10] });
    const ice = material({ friction: 0.02 });
    const body = world.createBody({ position: [0, 2] });
    world.createCollider(body, { shape: Shapes2D.circle(0.5), ...ice });
    world.createCollider(body, { shape: Shapes2D.box(0.5), position: [1, 0] });
    world.createCollider(body, { shape: Shapes2D.box([0.1, 0.2]), position: [-1, 0] });
    world.createCollider(body, {
      shape: Shapes2D.polygon([
        [0, 0],
        [1, 0],
        [0, 1],
      ]),
    });
    world.createCollider(body, { shape: Shapes2D.capsule(0.5, 0.1), position: [0, 1] });
    expect(world.getBodyColliders(body)).toHaveLength(5);
    world.simulate();
    expect(world.getLinearVelocity(body).y).toBeCloseTo(-10 / 60, 12);
    expect(() => Shapes2D.box([1, Number.NaN])).toThrow(ValidationError);
    expect(() => Shapes2D.polygon([[0, 0], { x: 1, y: Infinity }])).toThrow(ValidationError);
    expect(fromSubpath2).toBe(createWorld2D);
  });

  it("saves, encodes and restores world state", () => {
    const world = createWorld3D({ gravity: [0, -10, 0] });
    const body = world.createBody({ position: [0, 2, 0] });
    world.createCollider(body, {
      shape: Shapes3D.convexHull([
        [0, 0, 0],
        [1, 0, 0],
        [0, 1, 0],
        [0, 0, 1],
      ]),
    });
    world.simulate();
    const bytes = encodeWorldState(world.saveState());
    for (let i = 0; i < 10; i++) world.simulate();
    const y = world.getPosition(body).y;
    const copy = createWorld3D();
    copy.loadState(decodeWorldState(bytes, 3));
    for (let i = 0; i < 10; i++) copy.simulate();
    expect(copy.getPosition(body).y).toBe(y);
  });
});
