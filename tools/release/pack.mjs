import { createHash } from "node:crypto";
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
  git = (...args) => execFileSync("git", args, { encoding: "utf8" }).trim(),
  revision = git("rev-parse", "HEAD"),
  workingTree = git("status", "--porcelain") ? "modified" : "clean",
  version = JSON.parse(readFileSync("packages/physics/package.json", "utf8")).version,
  parent = values.output ? dirname(resolve(values.output)) : resolve("artifacts", "npm", version);
mkdirSync(parent, { recursive: true });
const staging = mkdtempSync(join(parent, ".pack-"));
try {
  const packages = packPackages(staging),
    verification = await verifyArchives(staging, packages),
    suffix =
      workingTree === "clean"
        ? ""
        : "-working-" +
          createHash("sha256")
            .update(packages.map((p) => p.sha256).join(","))
            .digest("hex")
            .slice(0, 12),
    output = values.output ? resolve(values.output) : join(parent, revision.slice(0, 12) + suffix),
    manifest = { version, revision, workingTree, verification, packages };
  if (
    git("rev-parse", "HEAD") !== revision ||
    (workingTree === "clean" && git("status", "--porcelain"))
  )
    throw new Error("Source changed while producing release archives");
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
