import { execFileSync } from "node:child_process";
import { mkdtempSync, readFileSync, rmSync } from "node:fs";
import { join, resolve } from "node:path";
import { tmpdir } from "node:os";
import assert from "node:assert/strict";
import { verifyMiniGame } from "./mini-game-host.mjs";
import { runtimeScenes } from "../../tests/fixtures/runtime-scenes.mjs";
const compiler =
  process.env.DOUYIN_GAME_COMPILER ??
  "/Applications/抖音开发者工具.app/Contents/Resources/app/app.content/node_modules/@byted-rspuck/ide/bin/rspuck";
const dir = mkdtempSync(join(tmpdir(), "ningy-tt-build-"));
try {
  for (const project of ["examples/douyin/dist", "artifacts/mini-games/douyin"]) {
    const output = join(dir, project.startsWith("examples") ? "game" : "acceptance");
    execFileSync(
      compiler,
      [
        "--compileType",
        "minigame",
        "--scene",
        "ide-simulator",
        "--input",
        resolve(project),
        "--output",
        output,
      ],
      { cwd: dir, stdio: "pipe", timeout: 90000 },
    );
    const config = JSON.parse(readFileSync(join(output, "app-config.json"), "utf8")),
      code = readFileSync(join(output, "game.js"), "utf8");
    assert.equal(config.deviceOrientation, "portrait");
    assert.ok(code.length > 0);
    const version = code.match(/var compilerVersion\s*=\s*"([^"]+)"/)?.[1];
    assert.ok(version, "Missing vendor compiler version");
    verifyMiniGame(
      code,
      "douyin/" + version,
      "tt",
      project.startsWith("artifacts") ? runtimeScenes() : undefined,
      true,
    );
    console.log(
      project +
        " compiled for ide-simulator by " +
        version +
        " (" +
        Buffer.byteLength(code) +
        " JavaScript bytes, emitted module executed in simulated host)",
    );
  }
} finally {
  rmSync(dir, { recursive: true, force: true });
}
