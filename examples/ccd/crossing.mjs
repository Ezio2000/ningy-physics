import { createWorld3D, sphere } from "@ningy/physics";
const world = createWorld3D({ timeStep: 0.1, gravity: [0, 0, 0], ccdMode: "sweep" });
const shape = sphere(0.5),
  collider = { restitution: 1 };
const a = world.createBody({ shape, collider, position: [-5, 0, 0], velocity: [100, 0, 0] });
const b = world.createBody({ shape, collider, position: [5, 0, 0], velocity: [-100, 0, 0] });
world.step();
console.log({ impacts: world.toiEvents, a: world.getBody(a), b: world.getBody(b) });
