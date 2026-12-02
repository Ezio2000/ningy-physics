import assert from "node:assert/strict";
import { mkdtempSync, rmSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { packPackages, verifyArchives } from "../release/packages.mjs";
const dir = mkdtempSync(join(tmpdir(), "ningy-archives-"));
try {
  const packages = packPackages(dir);
  const repeated = mkdtempSync(join(dir, "rebuilt-"));
  assert.deepEqual(
    packPackages(repeated),
    packages,
    "Release package hashes changed across independent builds",
  );
  const result = await verifyArchives(dir, packages);
  console.log(
    result.packages +
      " reproducible archives, independent offline installs and " +
      result.entryPoints +
      " entry points, strict declarations, simulations and state restore passed.",
  );
} finally {
  rmSync(dir, { recursive: true, force: true });
}
