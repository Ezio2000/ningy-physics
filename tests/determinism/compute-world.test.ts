import { expect, it } from "vitest";
import {
  createWorld3D,
  box3D,
  halfSpace3D,
  ParticleSystem3D,
  computeCapabilities,
} from "@ningy/physics";
it.runIf(computeCapabilities().simd)(
  "runs real rigid and particle entry points with identical JS, WASM and SIMD results",
  () => {
    const results = (["javascript", "wasm", "wasm-simd"] as const).map((computeBackend) => {
      const w = createWorld3D({ computeBackend, substeps: 2 });
      w.createBody({ shape: halfSpace3D([0, 1, 0]), type: "static" });
      const b = w.createBody({
        shape: box3D([0.2, 0.3, 0.4]),
        position: [0, 2, 0],
        angularVelocity: [0.2, 1, 0.4],
      });
      const p = new ParticleSystem3D({ computeBackend }),
        id = p.create({ position: [0.1, 0.2, 0.3], velocity: [1, 2, 3] });
      for (let i = 0; i < 240; i++) {
        w.step();
        p.step(1 / 120);
      }
      return {
        body: w.getBody(b),
        particle: p.state(id),
        impulses: w.getContacts().map((c) => c.normalImpulse),
      };
    });
    expect(results[1]).toEqual(results[0]);
    expect(results[2]).toEqual(results[0]);
  },
);
