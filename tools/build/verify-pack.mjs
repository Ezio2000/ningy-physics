import { execFileSync } from "node:child_process";
import { mkdtempSync, readdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join, resolve } from "node:path";

const dir = mkdtempSync(join(tmpdir(), "ningy-consumer-"));
try {
  execFileSync("pnpm", ["-r", "--filter", "./packages/*", "pack", "--pack-destination", dir], {
    stdio: "pipe",
  });
  const tarballs = readdirSync(dir).filter((name) => name.endsWith(".tgz"));
  writeFileSync(
    join(dir, "package.json"),
    JSON.stringify({ name: "archive-consumer", private: true, type: "module" }),
  );
  execFileSync(
    "npm",
    [
      "install",
      "--offline",
      "--ignore-scripts",
      "--no-audit",
      "--no-fund",
      "--no-package-lock",
      ...tarballs.map((name) => join(dir, name)),
    ],
    { cwd: dir, stdio: "pipe" },
  );
  const program = `import { createWorld3D, sphere } from "@ningy/physics";
import { createWorld2D, circle } from "@ningy/physics/d2";
import { halfSpace3D } from "@ningy/physics/d3";
const world = createWorld3D();
world.createBody({type:"static",shape:halfSpace3D([0,1,0])});
const ball=world.createBody({shape:sphere(1),position:[0,3,0]});
for(let i=0;i<120;i++)world.step();
const flat=createWorld2D();flat.createBody({shape:circle(1)});flat.step();
if(Math.abs(world.getBody(ball).position[1]-1)>.002)throw new Error("Archive simulation failed");
`;
  writeFileSync(join(dir, "consumer.ts"), program);
  writeFileSync(join(dir, "consumer.mjs"), program);
  execFileSync(
    resolve("node_modules/.bin/tsc"),
    ["--strict", "--noEmit", "--module", "NodeNext", "--target", "ES2022", "consumer.ts"],
    { cwd: dir, stdio: "inherit" },
  );
  execFileSync(process.execPath, ["consumer.mjs"], { cwd: dir, stdio: "inherit" });
  const installed = readdirSync(join(dir, "node_modules")).filter((n) => !n.startsWith("."));
  if (installed.length !== 1 || installed[0] !== "@ningy")
    throw new Error("Unexpected runtime dependency");
  for (const name of readdirSync(join(dir, "node_modules", "@ningy"))) {
    const manifest = JSON.parse(
      readFileSync(join(dir, "node_modules", "@ningy", name, "package.json")),
    );
    for (const [dep, version] of Object.entries(manifest.dependencies ?? {}))
      if (!dep.startsWith("@ningy/") || version.startsWith("workspace:"))
        throw new Error("Invalid packed dependency " + dep);
  }
  console.log(
    tarballs.length + " archives installed offline; public declarations and simulations passed.",
  );
} finally {
  rmSync(dir, { recursive: true, force: true });
}
