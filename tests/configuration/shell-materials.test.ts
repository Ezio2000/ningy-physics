import { createHash } from "node:crypto";
import { readFileSync } from "node:fs";
import { expect, it } from "vitest";
import {
  createWorld3D,
  connectParticles,
  connectedParticles,
  openWorld,
  saveWorld,
  SoftMesh,
  ParticleSystem3D,
  PhysicsWorld3D,
} from "@ningy/physics";
import { DistanceConstraints } from "@ningy/physics-constraints";
import { stateRecord, stateArray, copyStateValue } from "@ningy/physics-core";
function coefficients(mesh: SoftMesh) {
  const state = stateRecord(mesh.snapshot()),
    data = new DistanceConstraints(),
    roles = stateArray(stateRecord(state.edgeMaterials).roles);
  data.loadState(copyStateValue(state.constraints), () => {});
  return [...data.data.fields.compliance.slice(0, data.size)].map((v, i) => [roles[i], v]);
}
it("updates axial and diagonal families independently and restores a pending change before projection", () => {
  const w = createWorld3D({ gravity: [0, 0, 0] }),
    p = new ParticleSystem3D({ gravity: [0, 0, 0] });
  const cloth = SoftMesh.cloth(p, {
    name: "sheet",
    origin: [0, 1, 0],
    rows: 3,
    columns: 3,
    spacing: 0.3,
    compliance: 0.01,
    shearCompliance: 0.2,
  });
  connectParticles(w, p, { name: "fabric" });
  const initial = cloth.constraintCount;
  cloth.configuration.update({
    stretchCompliance: 0.025,
    shearCompliance: 0.5,
    bendingCompliance: 0,
    iterations: 12,
  });
  const copy = openWorld(saveWorld(w));
  if (!(copy instanceof PhysicsWorld3D)) throw Error("dimension");
  const c = connectedParticles(copy, "fabric").stageResource("sheet");
  if (!(c instanceof SoftMesh)) throw Error("missing fabric");
  w.step();
  copy.step();
  expect(copy.snapshot()).toEqual(w.snapshot());
  expect(c.constraintCount).toBeGreaterThan(initial);
  const rows = coefficients(c);
  expect(rows).toContainEqual([0, 0.025]);
  expect(rows).toContainEqual([1, 0.5]);
  c.configuration.update({
    shearCompliance: "stretch",
    stretchCompliance: 0.33,
    bendingCompliance: "disabled",
  });
  copy.step();
  expect(coefficients(c).every(([, v]) => v === 0.33)).toBe(true);
  expect(c.constraintCount).toBe(initial);
});
it("builds and removes rope bends at a substep and prevents bends from spanning a deleted joint", () => {
  const p = new ParticleSystem3D({ gravity: [0, 0, 0] }),
    r = SoftMesh.rope(p, { start: [0, 0, 0], end: [3, 0, 0], segments: 3 });
  expect(r.constraintCount).toBe(3);
  r.configuration.update({ bendingCompliance: 0.02 });
  p.step(0.01);
  expect(r.constraintCount).toBe(5);
  r.configuration.update({ bendingCompliance: "disabled" });
  p.step(0.01);
  expect(r.constraintCount).toBe(3);
  r.configuration.update({ bendingCompliance: 0 });
  p.step(0.01);
  p.destroy(r.vertices[1]!);
  expect(r.constraintCount).toBe(1);
  r.configuration.update({ bendingCompliance: "disabled" });
  p.step(0.01);
  r.configuration.update({ bendingCompliance: 0.1 });
  p.step(0.01);
  expect(r.constraintCount).toBe(1);
});
it("continues an actual rc.0 cloth and rope archive with the same 30-step position and velocity bytes", () => {
  const w = openWorld(readFileSync(new URL("../fixtures/shell-rc0.bin", import.meta.url)));
  if (!(w instanceof PhysicsWorld3D)) throw Error("dimension");
  const p = connectedParticles(w, "elastic"),
    cloth = p.stageResource("cloth"),
    rope = p.stageResource("rope");
  if (!(cloth instanceof SoftMesh) || !(rope instanceof SoftMesh))
    throw Error("missing archive resources");
  expect(cloth.configuration.resolve()).toMatchObject({
    iterations: 9,
    stretchCompliance: 0.01,
    shearCompliance: 0.08,
    bendingCompliance: 0.02,
  });
  expect(rope.configuration.resolve()).toMatchObject({
    iterations: 6,
    stretchCompliance: 0.04,
    bendingCompliance: 0.2,
  });
  for (let i = 0; i < 30; i++) w.step();
  const h = createHash("sha256");
  for (const name of ["x", "y", "z", "vx", "vy", "vz"] as const) {
    const v = p.data.fields[name].subarray(0, p.size);
    h.update(new Uint8Array(v.buffer, v.byteOffset, v.byteLength));
  }
  expect(h.digest("hex")).toBe("ed3f3df5dce235b6b62134ac2d4d2cd94143fb8f847993f50ce10ff2218f4d36");
});
