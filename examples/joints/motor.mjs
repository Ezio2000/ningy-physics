import { createWorld2D, box2D } from "@ningy/physics";
const world = createWorld2D({ gravity: [0, 0], frequency: 120 }),
  bearing = world.createBody({ type: "static" }),
  arm = world.createBody({ mass: 2, shape: box2D([1, 0.1]) });
const hinge = world.createJoint({
  kind: "revolute",
  bodyA: bearing,
  bodyB: arm,
  axes: {
    rz: {
      mode: "limited",
      lower: -1,
      upper: 1,
      drive: { position: 0.5, frequency: 3, dampingRatio: 1, maximum: 20 },
    },
  },
});
for (let i = 0; i < 360; i++) world.step();
console.log({ angle: world.getBody(arm).angle, feedback: world.jointFeedback(hinge) });
