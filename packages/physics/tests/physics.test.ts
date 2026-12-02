import { describe, expect, it } from "vitest";
import { Shapes3D, ValidationError, createWorld3D, material, solverSchema } from "@ningy/physics";
import { createWorld3D as fromSubpath } from "@ningy/physics/d3";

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
    expect(world.getBodyColliders(body)).toHaveLength(4);
    expect(() => Shapes3D.box([1, 0, 1])).toThrow(ValidationError);
    expect(fromSubpath).toBe(createWorld3D);
  });
});
