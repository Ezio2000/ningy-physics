/**
 * Getting started in 2D: builds a 20-row box pyramid, knocks a ball into
 * it, and prints how many bodies are still awake and where the apex ended.
 *
 * Run: pnpm example:2d
 */
import { Shapes2D, createWorld2D } from "@ningy/physics";

const world = createWorld2D({ gravity: [0, -10], timeStep: 1 / 60 });

const ground = world.createBody({ type: "static", position: [0, -0.5] });
world.createCollider(ground, { shape: Shapes2D.box(40, 0.5) });

const crate = Shapes2D.box(0.5);
const rows = 20;
let apex = undefined;
for (let row = 0; row < rows; row++) {
  for (let i = 0; i < rows - row; i++) {
    const body = world.createBody({ position: [i * 1.05 - (rows - 1 - row) * 0.525, 0.5 + row] });
    world.createCollider(body, { shape: crate, friction: 0.6 });
    apex = body;
  }
}

for (let frame = 0; frame < 60 * 3; frame++) world.step(1 / 60);
const before = world.getPosition(apex!);
console.log(
  `pyramid settled: awake ${world.statistics.awakeBodyCount}/${world.statistics.bodyCount}`,
);
console.log(`apex at (${before.x.toFixed(3)}, ${before.y.toFixed(3)})`);

// A 1 m ball at 5000 kg/m² weighs about 15 crates (1000 kg/m² by default).
const ball = world.createBody({ position: [-25, 5], linearVelocity: [30, 0] });
world.createCollider(ball, { shape: Shapes2D.circle(1), density: 5000 });

let events = 0;
for (let frame = 0; frame < 60 * 6; frame++) {
  world.step(1 / 60);
  events += world.contactBegan.length;
}
const after = world.getPosition(apex!);
console.log(
  `after impact: ${events} contact begin events, awake ${world.statistics.awakeBodyCount}`,
);
console.log(`apex at (${after.x.toFixed(3)}, ${after.y.toFixed(3)})`);
