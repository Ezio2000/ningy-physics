import { createHash } from "node:crypto";
import { execFileSync } from "node:child_process";
import {
  copyFileSync,
  cpSync,
  mkdtempSync,
  readFileSync,
  readdirSync,
  rmSync,
  writeFileSync,
} from "node:fs";
import { PackedPositions } from "@ningy/physics-compute";
import { Worker } from "node:worker_threads";
import { once } from "node:events";
import { tmpdir } from "node:os";
import { basename, join, resolve } from "node:path";
const json = (file) => JSON.parse(readFileSync(file, "utf8"));
export function packPackages(directory) {
  // A project-reference rebuild can leave outputs of deleted sources in dist.
  // Compile into a fresh workspace so the archives contain only current emissions.
  const dirs = readdirSync("packages"),
    manifests = dirs.map((dir) => json(join("packages", dir, "package.json"))),
    versions = new Map(manifests.map((m) => [m.name, m.version]));
  const stage = mkdtempSync(join(tmpdir(), "ningy-source-pack-"));
  try {
    const { name, version, type, packageManager } = json("package.json");
    writeFileSync(
      join(stage, "package.json"),
      JSON.stringify({ name, version, type, packageManager, private: true }),
    );
    for (const file of ["tsconfig.json", "tsconfig.base.json", "pnpm-workspace.yaml", "LICENSE"])
      copyFileSync(file, join(stage, file));
    const generated = new Set(["dist", ".cache", "node_modules"]);
    cpSync("packages", join(stage, "packages"), {
      recursive: true,
      filter: (p) => !generated.has(basename(p)),
    });
    const options = { cwd: stage, stdio: "pipe" };
    execFileSync(
      "pnpm",
      ["install", "--offline", "--prod", "--ignore-scripts", "--no-frozen-lockfile"],
      options,
    );
    execFileSync(resolve("node_modules/.bin/tsc"), ["-b"], options);
    // pnpm resolves workspace ranges concurrently and can vary JSON key order.
    // Write the declared workspace versions in a fixed order before packing.
    for (const [i, dir] of dirs.entries()) {
      const manifest = manifests[i];
      if (!manifest.dependencies) continue;
      const deps = Object.entries(manifest.dependencies).sort(([a], [b]) => a.localeCompare(b));
      const resolved = Object.fromEntries(
        deps.map(([name, range]) => {
          const version = versions.get(name);
          if (!version || range !== "workspace:*")
            throw new Error("Unexpected internal dependency " + name + " " + range);
          return [name, version];
        }),
      );
      writeFileSync(
        join(stage, "packages", dir, "package.json"),
        JSON.stringify({ ...manifest, dependencies: resolved }, null, 2) + "\n",
      );
    }
    execFileSync(
      "pnpm",
      ["-r", "--filter", "./packages/*", "pack", "--pack-destination", resolve(directory)],
      options,
    );
  } finally {
    rmSync(stage, { recursive: true, force: true });
  }
  const files = readdirSync(directory)
    .filter((n) => n.endsWith(".tgz"))
    .sort();
  const expected = manifests.sort((a, b) => a.name.localeCompare(b.name));
  if (files.length !== expected.length) throw new Error("Incorrect packed package count");
  return expected.map((p) => {
    const file = p.name.replace("@", "").replace("/", "-") + "-" + p.version + ".tgz";
    if (!files.includes(file)) throw new Error("Missing " + p.name);
    const data = readFileSync(join(directory, file));
    return {
      name: p.name,
      version: p.version,
      file,
      bytes: data.byteLength,
      sha256: createHash("sha256").update(data).digest("hex"),
    };
  });
}
// The dedicated-worker entry installs a message listener. Exercise it in an actual
// thread with the same two host methods a browser provides to a module worker.
async function verifyWorker(directory) {
  const path = join(directory, "dedicated-worker.mjs");
  writeFileSync(
    path,
    [
      'import { parentPort } from "node:worker_threads";',
      "globalThis.self = { addEventListener: (type, f) => parentPort.on(type, data => f({data})), postMessage: data => parentPort.postMessage(data) };",
      'await import("@ningy/physics-compute/worker");',
    ].join("\n"),
  );
  const worker = new Worker(path);
  try {
    const layout = new PackedPositions(1, 2),
      points = new SharedArrayBuffer(layout.bytes),
      queues = new Int32Array(new SharedArrayBuffer(8));
    queues[1] = 1;
    layout.view(points, 2)[0] = 6;
    layout.view(points, 4)[0] = 1;
    const reply = once(worker, "message", { signal: AbortSignal.timeout(15000) });
    worker.postMessage({
      id: 7,
      lane: 0,
      lanes: 1,
      queues: queues.buffer,
      task: { kind: "positions", points, count: 1, dimension: 2, dt: 0.25, batchSize: 1 },
    });
    const [result] = await reply;
    if (result.id !== 7 || result.chunks !== 1 || layout.view(points, 0)[0] !== 1.5)
      throw new Error("Packed worker failed to advance shared coordinates");
  } finally {
    await worker.terminate();
  }
}
function verifyIndividualPackages(directory, packages, manifests) {
  const files = new Map(packages.map((p) => [p.name, "file:" + resolve(directory, p.file)]));
  const install = mkdtempSync(join(tmpdir(), "ningy-individual-"));
  try {
    for (const { name } of packages) {
      const dependencies = new Set();
      const collect = (current) => {
        for (const dep of Object.keys(manifests.get(current).dependencies ?? {})) {
          if (dependencies.has(dep)) continue;
          dependencies.add(dep);
          collect(dep);
        }
      };
      collect(name);
      const dir = mkdtempSync(join(install, "consumer-"));
      writeFileSync(
        join(dir, "package.json"),
        JSON.stringify({
          name: "isolated-consumer",
          private: true,
          type: "module",
          dependencies: { [name]: files.get(name) },
          overrides: Object.fromEntries([...dependencies].map((dep) => [dep, files.get(dep)])),
        }),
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
        ],
        { cwd: dir, stdio: "pipe" },
      );
      const scope = join(dir, "node_modules", "@ningy");
      const found = readdirSync(scope)
        .map((d) => "@ningy/" + d)
        .sort();
      if (JSON.stringify(found) !== JSON.stringify([name, ...dependencies].sort()))
        throw new Error("Unexpected installed closure for " + name);
      execFileSync(
        process.execPath,
        [
          "--input-type=module",
          "-e",
          "import * as api from " +
            JSON.stringify(name) +
            "; if(!Object.keys(api).length)throw Error('Empty API')",
        ],
        { cwd: dir, stdio: "inherit" },
      );
    }
  } finally {
    rmSync(install, { recursive: true, force: true });
  }
}
export async function verifyArchives(directory, packages) {
  const dir = mkdtempSync(join(tmpdir(), "ningy-consumer-"));
  try {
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
        ...packages.map((p) => resolve(directory, p.file)),
      ],
      { cwd: dir, stdio: "pipe" },
    );
    const root = join(dir, "node_modules"),
      scopes = readdirSync(root).filter((n) => !n.startsWith("."));
    if (
      scopes.length !== 1 ||
      scopes[0] !== "@ningy" ||
      readdirSync(join(root, "@ningy")).length !== packages.length
    )
      throw new Error("Unexpected runtime dependency set");
    const manifests = new Map(),
      imports = [],
      sideEffects = [];
    for (const { name, version } of packages) {
      const m = json(join(root, name, "package.json"));
      manifests.set(name, m);
      if (m.version !== version) throw new Error("Incorrect installed version");
      for (const [dep, v] of Object.entries(m.dependencies ?? {}))
        if (!dep.startsWith("@ningy/") || v.startsWith("workspace:"))
          throw new Error("Unresolved dependency " + dep);
      for (const path of Object.keys(m.exports)) {
        const specifier = name + (path === "." ? "" : path.slice(1));
        if (specifier === "@ningy/physics-compute/worker") {
          sideEffects.push("import " + JSON.stringify(specifier) + ";");
          continue;
        }
        imports.push(
          "import * as api" + imports.length + " from " + JSON.stringify(specifier) + ";",
        );
      }
    }
    const program =
      imports.join("\n") +
      "\n" +
      imports
        .map(
          (_, i) =>
            "if(!Object.keys(api" + i + ').length)throw new Error("Empty entry ' + i + '");',
        )
        .join("\n") +
      `
import {createWorld3D,halfSpace3D,sphere,createParameterCatalog,saveWorld,openWorld,stateHash} from "@ningy/physics";
import {createWorld2D,circle,ParticleSystem2D,Fluid2D,connectParticles2D} from "@ningy/physics/d2";
import {ParticleSystem3D,SoftMesh,Fluid3D,connectParticles,createRagdoll,connectArticulation} from "@ningy/physics/d3";
const rigid=createWorld3D({frequency:120});rigid.createBody({type:"static",shape:halfSpace3D([0,1,0])});const b=rigid.createBody({shape:sphere(.5),position:[0,2,0]});for(let i=0;i<240;i++)rigid.step();
if(Math.abs(rigid.getBody(b).position[1]-.5)>.003||stateHash(openWorld(saveWorld(rigid)).snapshot())!==stateHash(rigid.snapshot()))throw new Error("Rigid archive simulation failed");
const flat=createWorld2D({gravity:[0,0]}),p=new ParticleSystem2D({gravity:[0,0]});p.create({position:[0,0]});new Fluid2D(p);connectParticles2D(flat,p);flat.createBody({shape:circle(.2),position:[2,0]});flat.step();
const spatial=new ParticleSystem3D({gravity:[0,0,0]});SoftMesh.rope(spatial,{segments:2,start:[0,4,0],end:[1,4,0]});new Fluid3D(spatial);connectParticles(rigid,spatial,{name:"material"});connectArticulation(rigid,"tree",createRagdoll());rigid.step();if(rigid.restart().getExtension("material")?.kind!=="particle-group")throw new Error("Installed spatial material restart failed");
if(flat.stepCount!==1||createParameterCatalog(3).get("fluid.restDensity").parameter.unit!=="kg/m³")throw new Error("Installed planar or configuration API failed");
`;
    writeFileSync(join(dir, "consumer.ts"), program + "\n" + sideEffects.join("\n"));
    writeFileSync(join(dir, "consumer.mjs"), program);
    execFileSync(
      resolve("node_modules/.bin/tsc"),
      ["--strict", "--noEmit", "--module", "NodeNext", "--target", "ES2022", "consumer.ts"],
      { cwd: dir, stdio: "inherit" },
    );
    execFileSync(process.execPath, ["consumer.mjs"], { cwd: dir, stdio: "inherit" });
    await verifyWorker(dir);
    verifyIndividualPackages(directory, packages, manifests);
    return {
      packages: packages.length,
      isolatedInstalls: packages.length,
      entryPoints: imports.length + sideEffects.length,
    };
  } finally {
    rmSync(dir, { recursive: true, force: true });
  }
}
