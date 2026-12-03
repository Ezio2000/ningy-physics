import { createWorld2D } from "@ningy/physics";
const world = createWorld2D({ gravity: [0, 0], timeStep: 1 / 240, integrator: "velocity-verlet" });
world.forceFields.set("center", {
  kind: "point-gravity",
  center: [0, 0],
  gravitationalParameter: 1,
});
const body = world.createBody({ position: [1, 0], velocity: [0, 1] });
for (let i = 0; i < 1508; i++) world.step();
console.log(world.getBody(body));
