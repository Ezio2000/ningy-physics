import { mkdtempSync, rmSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { packPackages, verifyArchives } from "../release/packages.mjs";
const dir = mkdtempSync(join(tmpdir(), "ningy-archives-"));
try {
  const packages = packPackages(dir),
    result = await verifyArchives(dir, packages);
  console.log(
    result.packages +
      " independent offline installs; all " +
      result.entryPoints +
      " entry points, strict declarations, simulations and state restore passed.",
  );
} finally {
  rmSync(dir, { recursive: true, force: true });
}
