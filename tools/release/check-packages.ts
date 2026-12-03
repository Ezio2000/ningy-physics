/**
 * Release check: clean build, `pnpm pack` of every package, inspection of
 * each tarball (contents, manifest, entry points), installation of all
 * tarballs into an isolated project without the network, and a smoke
 * import of every package from that install. Publishing is not part of
 * it. Usage: pnpm release:check
 */
import { execFileSync } from "node:child_process";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";

const root = path.resolve(import.meta.dirname, "../..");
const work = fs.mkdtempSync(path.join(os.tmpdir(), "ningy-release-"));
const problems: string[] = [];
const run = (command: string, args: string[], cwd = root) =>
  execFileSync(command, args, { cwd, encoding: "utf8", stdio: ["ignore", "pipe", "pipe"] });

// 1. Clean build: tsc -b never removes outputs of deleted sources.
const packageDirs = fs
  .readdirSync(path.join(root, "packages"))
  .filter((name) => fs.existsSync(path.join(root, "packages", name, "package.json")))
  .sort();
for (const name of packageDirs) {
  for (const dir of ["dist", ".cache"]) {
    fs.rmSync(path.join(root, "packages", name, dir), { recursive: true, force: true });
  }
}
run("npx", ["tsc", "-b"]);

// 2. Pack and inspect.
const tarballs: string[] = [];
const names: string[] = [];
for (const name of packageDirs) {
  const dir = path.join(root, "packages", name);
  const output = run("pnpm", ["pack", "--pack-destination", work], dir).trim().split("\n");
  const tarball = output[output.length - 1]!.trim();
  tarballs.push(tarball);
  const files = run("tar", ["-tzf", tarball]).trim().split("\n");
  const manifest = JSON.parse(run("tar", ["-xzOf", tarball, "package/package.json"])) as {
    name: string;
    description?: string;
    types?: string;
    exports?: Record<string, { types?: string; import?: string }>;
    dependencies?: Record<string, string>;
    publishConfig?: { access?: string };
  };
  names.push(manifest.name);
  const has = (file: string) => files.includes(`package/${file.replace(/^\.\//, "")}`);
  const fail = (reason: string) => problems.push(`${manifest.name}: ${reason}`);
  if (!has("README.md")) fail("README.md missing");
  if (!manifest.description) fail("description missing");
  if (manifest.publishConfig?.access !== "restricted")
    fail("publishConfig.access is not restricted");
  for (const file of files) {
    if (/^package\/(src|tests|\.cache)\//.test(file) || file.endsWith(".tsbuildinfo")) {
      fail(`unexpected file ${file}`);
    }
  }
  if (manifest.types === undefined || !has(manifest.types))
    fail("types entry missing from the tarball");
  for (const [subpath, target] of Object.entries(manifest.exports ?? {})) {
    for (const file of [target.types, target.import]) {
      if (file === undefined || !has(file)) fail(`export "${subpath}" points to a missing file`);
    }
  }
  for (const [dependency, range] of Object.entries(manifest.dependencies ?? {})) {
    if (range.startsWith("workspace:")) fail(`dependency ${dependency} keeps ${range}`);
    if (!dependency.startsWith("@ningy/")) fail(`third-party runtime dependency ${dependency}`);
  }
  console.log(
    `${manifest.name.padEnd(30)} ${files.length} files, ${(fs.statSync(tarball).size / 1024).toFixed(1)} KiB`,
  );
}

// 3. Install the tarballs into an isolated project, offline, and import every package.
const project = path.join(work, "project");
fs.mkdirSync(project);
fs.writeFileSync(
  path.join(project, "package.json"),
  JSON.stringify({ name: "smoke", private: true, type: "module" }),
);
run(
  "npm",
  ["install", "--offline", "--no-audit", "--no-fund", "--ignore-scripts", ...tarballs],
  project,
);
const smoke = `
${names.map((name, i) => `import * as m${i} from "${name}";`).join("\n")}
const modules = [${names.map((_, i) => `m${i}`).join(", ")}];
for (const m of modules) if (Object.keys(m).length === 0) throw new Error("empty module");
const { createWorld3D, Shapes3D } = m${names.indexOf("@ningy/physics")};
const world = createWorld3D({ gravity: [0, -10, 0] });
const body = world.createBody({ position: [0, 1, 0] });
world.createCollider(body, { shape: Shapes3D.sphere(0.5) });
for (let i = 0; i < 60; i++) world.simulate();
if (!(world.getPosition(body).y < 1)) throw new Error("the body did not fall");
console.log("imported " + modules.length + " packages; a body fell to y = " + world.getPosition(body).y.toFixed(3));
`;
fs.writeFileSync(path.join(project, "smoke.mjs"), smoke);
console.log(run("node", ["smoke.mjs"], project).trim());
fs.rmSync(work, { recursive: true, force: true });

if (problems.length > 0) {
  console.error(`\n${problems.length} problem(s):\n${problems.join("\n")}`);
  process.exit(1);
}
console.log("\nRelease check passed (nothing was published).");
