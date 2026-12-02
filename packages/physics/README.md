# @ningy/physics

Create a two- or three-dimensional rigid world with `createWorld2D` or `createWorld3D`. Body handles are local to one world. Supply seconds to `advance`, or call `step` for one exact fixed tick.

```ts
import { createWorld3D, sphere, halfSpace3D } from "@ningy/physics";
const world = createWorld3D({ timeStep: 1 / 120, substeps: 2 });
world.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
const ball = world.createBody({ shape: sphere(0.5), position: [0, 5, 0] });
for (let i = 0; i < 240; i++) world.step();
const state = world.getBody(ball);
```

The package exports `/d2`, `/d3`, `/rigidbody`, `/configuration`, `/diagnostics`, `/particles`, `/softbody` and `/fluid`. Rigid shapes currently include disks, spheres, oriented boxes and static half-spaces. Distances are in metres and angles in radians. All runtime dependencies belong to the Ningy workspace.
