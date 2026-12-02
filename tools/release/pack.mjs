import { execFileSync } from "node:child_process";
import {
  existsSync,
  mkdirSync,
  mkdtempSync,
  readFileSync,
  renameSync,
  rmSync,
  writeFileSync,
} from "node:fs";
import { dirname, join, resolve } from "node:path";
import { parseArgs } from "node:util";
import { packPackages, verifyArchives } from "./packages.mjs";
const { values } = parseArgs({ options: { output: { type: "string" } } }),
  revision = execFileSync("git", ["rev-parse", "HEAD"], { encoding: "utf8" }).trim(),
  version = JSON.parse(readFileSync("packages/physics/package.json", "utf8")).version,
  output = resolve(values.output ?? join("artifacts", "npm", version, revision.slice(0, 12)));
mkdirSync(dirname(output), { recursive: true });
const staging = mkdtempSync(join(dirname(output), ".pack-"));
try {
  const packages = packPackages(staging),
    verification = await verifyArchives(staging, packages),
    manifest = { version, revision, verification, packages };
  const contents = JSON.stringify(manifest, null, 2) + "\n";
  writeFileSync(join(staging, "manifest.json"), contents);
  if (existsSync(output)) {
    if (readFileSync(join(output, "manifest.json"), "utf8") !== contents)
      throw new Error("Existing archive set differs; choose another output directory");
  } else renameSync(staging, output);
  console.log(
    verification.packages +
      " archives and " +
      verification.entryPoints +
      " entry points verified at " +
      output,
  );
} finally {
  if (existsSync(staging)) rmSync(staging, { recursive: true, force: true });
}
