import { Bodies2D, Bodies3D } from "@ningy/physics-dynamics";
import { measure } from "../../tools/benchmark/sample.mjs";
export function benchmarkDynamics(dimension, count, hz = 60) {
  const b = dimension === 2 ? new Bodies2D(count) : new Bodies3D(count);
  const gravity = dimension === 2 ? [0, -9.81] : [0, -9.81, 0];
  const options = dimension === 2 ? { angularVelocity: 1 } : { angularVelocity: [0, 1, 0] };
  for (let i = 0; i < count; i++) b.add(i, options);
  const dt = 1 / hz;
  return measure("dynamics.integrate", { dimension, bodies: count, hz }, () => {
    b.integrateVelocities(dt, gravity);
    b.integratePositions(dt);
  });
}
