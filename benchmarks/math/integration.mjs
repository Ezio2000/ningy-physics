import { OdeIntegrator, SecondOrderIntegrator } from "@ningy/physics-math";
import { measure } from "../../tools/benchmark/sample.mjs";
export function benchmarkIntegration(rows = 10000) {
  const ode = new OdeIntegrator(rows),
    verlet = new SecondOrderIntegrator(rows),
    x = new Float64Array(rows).fill(1),
    v = new Float64Array(rows);
  const f = (_t, y, out) => {
    for (let i = 0; i < rows; i++) out[i] = -y[i];
  };
  return [
    measure("math.rk4", { rows }, () => ode.step("rk4", 0, 1 / 240, x, f)),
    measure("math.velocity-verlet", { rows }, () =>
      verlet.step("velocity-verlet", 0, 1 / 240, x, v, f),
    ),
  ];
}
