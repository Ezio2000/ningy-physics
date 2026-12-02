import assert from "node:assert/strict";
import { runtimeCriteria } from "../../configs/testing/runtime-scenes.mjs";

/** Replays must match bitwise within a host. Numerical tolerances compare independent engines. */
export function compareRuntime(runtime, scenes, references) {
  assert.deepEqual(
    Object.keys(scenes).sort(),
    Object.keys(runtimeCriteria).sort(),
    runtime + " scene coverage",
  );
  return Object.fromEntries(
    Object.entries(scenes).map(([name, s]) => {
      const ref = references[name],
        limits = runtimeCriteria[name],
        label = runtime + " " + name;
      assert.equal(s.hash, s.resumedHash, label + " replay");
      assert.equal(s.values.length, ref.values.length, label + " observable count");
      const error = Math.max(...s.values.map((n, i) => Math.abs(n - ref.values[i])));
      assert(Number.isFinite(error) && error <= limits.maxAbsoluteError, label + " error " + error);
      if (limits.exactHash) assert.equal(s.hash, ref.hash, label + " exact reference hash");
      return [name, { hash: s.hash, sameAsNode: s.hash === ref.hash, maxAbsoluteError: error }];
    }),
  );
}
