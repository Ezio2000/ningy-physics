/**
 * Getting started: drops a small pyramid of boxes and a ball onto the
 * ground, prints the resting positions and the contact events.
 *
 * Run: pnpm example
 */
import { Shapes3D, createWorld3D, material } from "@ningy/physics";

const world = createWorld3D({
  gravity: [0, -9.81, 0],
  timeStep: 1 / 120,
  solver: { velocityIterations: 10, positionIterations: 3 },
});

const ground = world.createBody({ type: "static", position: [0, -0.5, 0] });
world.createCollider(ground, { shape: Shapes3D.box(20, 0.5, 20) });

const crate = Shapes3D.box(0.5);
const wood = material({ density: 600, friction: 0.7 });
const boxes = [];
for (let row = 0; row < 4; row++) {
  for (let i = 0; i < 4 - row; i++) {
    const body = world.createBody({ position: [i * 1.05 - (3 - row) * 0.525, 0.5 + row, 0] });
    world.createCollider(body, { shape: crate, ...wood });
    boxes.push(body);
  }
}

const ball = world.createBody({ position: [-6, 1, 0], linearVelocity: [8, 3, 0] });
world.createCollider(ball, { shape: Shapes3D.sphere(0.4), density: 2000, restitution: 0.3 });

let events = 0;
for (let frame = 0; frame < 60 * 5; frame++) {
  world.step(1 / 60);
  events += world.contactBegan.length;
}

console.log(`bodies: ${world.statistics.bodyCount}, awake: ${world.statistics.awakeBodyCount}`);
console.log(`contact begin events: ${events}`);
for (const body of boxes) {
  const p = world.getPosition(body);
  console.log(`box ${body}: (${p.x.toFixed(2)}, ${p.y.toFixed(2)}, ${p.z.toFixed(2)})`);
}
