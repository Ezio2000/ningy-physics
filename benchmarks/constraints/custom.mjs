import { rackWorld } from "../../examples/constraints/rack.mjs";
import { environment, measure } from "../../tools/benchmark/sample.mjs";
import { pathToFileURL } from "node:url";
import assert from "node:assert/strict";
import { DistanceConstraints } from "@ningy/physics-constraints";
import { Float64Columns, IndexedFloat64Columns } from "@ningy/physics-memory";
export function benchmarkEndpointRestore(count = 10000) {
  const source = new DistanceConstraints(undefined, count);
  for (let i = 0; i < count; i++) source.create(i, i + 1, 0.75);
  const archive = source.data.captureState();
  return [
    ["float64", new Float64Columns(archive.fields, count)],
    ["uint32", new IndexedFloat64Columns(archive.fields, ["keyA", "keyB"], count)],
  ].map(([keys, store]) => {
    const sample = measure(
      "constraint.restore-columns",
      { keys, rows: count, reservedBytes: store.byteLength },
      () =>
        store.loadState(
          archive,
          (field, value) =>
            Number.isFinite(value) || (field === "breakForce" && value === Infinity),
        ),
    );
    assert.deepEqual(store.captureState(), archive);
    return sample;
  });
}
export function benchmarkConstraints(count = 100) {
  const { world, pairs } = rackWorld(count);
  const sample = measure("constraint.rack", { constraints: count, hz: 120 }, () => {
    for (const [id] of pairs) world.applyTorque(id, 2);
    world.step();
  });
  const error = Math.max(
    ...pairs.map(([a, b]) =>
      Math.abs(0.5 * world.getBody(a).angularVelocity - world.getBody(b).velocity[0]),
    ),
  );
  return { ...sample, maxSpeedError: error, rowsPerSecond: (1000 * count) / sample.p50 };
}
if (process.argv[1] && pathToFileURL(process.argv[1]).href === import.meta.url)
  console.log(
    JSON.stringify(
      {
        environment: environment(),
        cases: [benchmarkConstraints(), ...benchmarkEndpointRestore()],
      },
      null,
      2,
    ),
  );
