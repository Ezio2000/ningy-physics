# @ningy/physics-math

Planar and spatial vectors, row-major square matrices, unit quaternions, rigid transforms, symmetric inertia tensors, interpolation and numerical methods. Transform composition maps a child point into its parent's world frame. Batched point transforms accept overlapping typed views.

`LinearSystem.factor` reuses a scaled pivoted LU factorization. `principalAxes` returns three ordered eigenvalues and a right-handed orthonormal basis. `bracketedRoot` accepts an optional derivative and falls back to bisection. The ODE integrators retain work vectors across steps. Position and velocity must occupy disjoint storage.

```ts
import { SecondOrderIntegrator } from "@ningy/physics-math";

const x = Float64Array.of(10),
  v = Float64Array.of(0);
const integrator = new SecondOrderIntegrator(1);
integrator.step("velocity-verlet", 0, 0.1, x, v, (_t, _p, out) => {
  out[0] = -9.81;
});
```
