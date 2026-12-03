import { createWorld3D, halfSpace3D, sphere } from "@ningy/physics";

const world = createWorld3D({ timeStep: 1 / 120, substeps: 2 });
world.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
const ball = world.createBody({ position: [0, 5, 0], shape: sphere(0.5) });
for (let i = 0; i < 240; i++) world.step();
const state = world.getBody(ball);
console.log(
  JSON.stringify({
    seconds: world.time,
    position: state.position,
    velocity: state.velocity,
    contacts: world.contactCount,
  }),
);
