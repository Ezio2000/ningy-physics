import assert from "node:assert/strict";
import { mkdtemp, readFile, rm } from "node:fs/promises";
import { join } from "node:path";
import { tmpdir } from "node:os";
import { execFileSync } from "node:child_process";
const dir = await mkdtemp(join(tmpdir(), "ningy-sandbox-")),
  file = join(dir, "state.json"),
  main = "apps/sandbox/src/main.mjs";
const run = (...args) =>
  JSON.parse(
    execFileSync(process.execPath, [main, ...args], { encoding: "utf8" })
      .trim()
      .split("\n")
      .at(-1),
  );
try {
  const full = run("--steps", "150", "--every", "150");
  run("--steps", "80", "--save", file);
  const restored = run("--resume", file, "--steps", "70", "--every", "150");
  assert.deepEqual(restored, full);
  const scene = JSON.parse(await readFile("apps/sandbox/scene.json", "utf8"));
  scene.dimension = 3;
  scene.world = { gravity: [0, 0, 0] };
  scene.actions = [];
  scene.bodies = [{ name: "ball", shape: { kind: "sphere", radius: 1 }, velocity: [0, 0, 1] }];
  const three = JSON.parse(
    execFileSync(process.execPath, [main, "-", "--steps", "60", "--every", "60"], {
      input: JSON.stringify(scene),
      encoding: "utf8",
    }),
  );
  assert(Math.abs(three.bodies.ball.position[2] - 1) < 1e-12);
  console.log(
    "CLI and stdin verified in 2D and 3D. Resumed tick 150 matched uninterrupted state " +
      full.hash +
      ".",
  );
} finally {
  await rm(dir, { recursive: true, force: true });
}
